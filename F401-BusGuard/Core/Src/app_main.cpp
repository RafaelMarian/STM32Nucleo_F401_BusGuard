#include "app_main.hpp"
#include "ring_buffer.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "cycle_counter.hpp"
#include "bus_guard_fsm.hpp"
#include "bus_engine.hpp"
#include "queue.h"
#include "replay_proto.hpp"
#include "i2c.h"

#include <cstring>
#include <cstdio>
#include <atomic>

extern "C" UART_HandleTypeDef huart2;

static BusGuardFsm g_fsm;
static StaticSemaphore_t g_fsm_mutex_buf;
static SemaphoreHandle_t g_fsm_mutex = nullptr;
static uint32_t g_last_step_us = 0;

static SpscRingBuffer<256> g_uart_rx_buf;
static uint8_t g_rx_byte = 0;

static StaticTask_t g_cli_tcb;
static StackType_t g_cli_stack[256];
static TaskHandle_t g_cli_handle = nullptr;
static StaticTask_t g_sup_tcb;
static StackType_t g_sup_stack[192];

static StaticTask_t g_bus_tcb;
static StackType_t g_bus_stack[256];
static BusStats g_bus_stats;
static std::atomic<bool> g_i2c_probe_req { false };

static constexpr UBaseType_t kReplayQueueLen = 8;
static constexpr UBaseType_t kHighWatermark = 7;
static constexpr UBaseType_t kLowWatermark = 4;

static StaticQueue_t g_replay_q_buf;
static uint8_t g_replay_q_storage[kReplayQueueLen * sizeof(ReplayFrame)];
static QueueHandle_t g_replay_q = nullptr;
static ReplayStats g_replay_stats;
static bool g_backpressure_active = false;

static const char* state_name(GuardState s) {
	switch (s) {
	case GuardState::Boot:
		return "Boot";
	case GuardState::Idle:
		return "Idle";
	case GuardState::Streaming:
		return "Streaming";
	case GuardState::Backpressure:
		return "Backpressure";
	case GuardState::BusRecovery:
		return "BusRecovery";
	case GuardState::FaultState:
		return "FaultState";
	}
	return "UNKNOWN";
}

static bool dispatch_fsm(GuardEvent ev, uint32_t &elapsed_us_out) {
	xSemaphoreTake(g_fsm_mutex, portMAX_DELAY);
	const uint32_t t0 = CycleCounter::now();
	const bool ok = g_fsm.dispatch(ev);
	const uint32_t t1 = CycleCounter::now();
	elapsed_us_out = CycleCounter::elapsed_us(t0, t1);
	g_last_step_us = elapsed_us_out;
	xSemaphoreGive(g_fsm_mutex);
	return ok;
}

static void bus_engine_task(void*) {
	alignas(4) static uint8_t tx_buf[16] = { 0xAA, 0x55, 0x01, 0x02, 0x03, 0x04,
			0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x00, 0x00 };
	alignas(4) static uint8_t rx_buf[16] = { 0 };
	uint8_t recovery_tries = 0;

	for (;;) {
		xSemaphoreTake(g_fsm_mutex, portMAX_DELAY);
		const GuardState st = g_fsm.state();
		xSemaphoreGive(g_fsm_mutex);

		if (st == GuardState::Streaming || st == GuardState::Backpressure) {
			recovery_tries = 0;

			ReplayFrame frame { };
			if (xQueueReceive(g_replay_q, &frame, pdMS_TO_TICKS(50)) == pdTRUE) {
				if (g_backpressure_active
						&& uxQueueMessagesWaiting(g_replay_q)
								<= kLowWatermark) {
					uint32_t us = 0;
					g_backpressure_active = false;
					dispatch_fsm(GuardEvent::QueueNormal, us);
				}

				tx_buf[3] = static_cast<uint8_t>(frame.sample_i16 & 0xFF);
				tx_buf[4] =
						static_cast<uint8_t>((frame.sample_i16 >> 8) & 0xFF);

				if (frame.cmd == ReplayFaultCmd::SpiBurst) {
					for (int i = 0; i < 6; ++i) {
						tx_buf[2]++;
						if (spi_loopback_check(tx_buf, rx_buf, sizeof(tx_buf),
								g_bus_stats)
								&& g_bus_stats.last_spi_us
										> g_replay_stats.max_spi_us) {
							g_replay_stats.max_spi_us = g_bus_stats.last_spi_us;
						}
						vTaskDelay(pdMS_TO_TICKS(15));
					}
				} else if (frame.cmd == ReplayFaultCmd::I2cProbe) {
					uint32_t us = 0;
					if (!i2c_probe_with_recovery(0x50, 1, g_bus_stats)) {
						dispatch_fsm(GuardEvent::BusError, us);
					}
				} else if (frame.cmd == ReplayFaultCmd::Backpressure) {
					uint32_t us = 0;
					dispatch_fsm(GuardEvent::QueueHigh, us);
					vTaskDelay(pdMS_TO_TICKS(100));
					dispatch_fsm(GuardEvent::QueueNormal, us);
				} else if (frame.cmd == ReplayFaultCmd::HardFault) {
					volatile uint32_t *bad =
							reinterpret_cast<volatile uint32_t*>(0x00000000);
					*bad = 1;
				} else {
					tx_buf[2]++;
					if (spi_loopback_check(tx_buf, rx_buf, sizeof(tx_buf),
							g_bus_stats)
							&& g_bus_stats.last_spi_us
									> g_replay_stats.max_spi_us) {
						g_replay_stats.max_spi_us = g_bus_stats.last_spi_us;
					}
				}
			} else {
				tx_buf[2]++;
				if (spi_loopback_check(tx_buf, rx_buf, sizeof(tx_buf),
						g_bus_stats)
						&& g_bus_stats.last_spi_us
								> g_replay_stats.max_spi_us) {
					g_replay_stats.max_spi_us = g_bus_stats.last_spi_us;
				}

				if (g_i2c_probe_req.exchange(false)) {
					uint32_t us = 0;
					if (!i2c_probe_with_recovery(0x50, 1, g_bus_stats)) {
						dispatch_fsm(GuardEvent::BusError, us);
					}
				}
			}
		} else if (st == GuardState::BusRecovery) {
			uint32_t us = 0;
			HAL_I2C_DeInit(&hi2c1);
			if (HAL_I2C_Init(&hi2c1) == HAL_OK) {
				++g_bus_stats.i2c_recoveries;
				recovery_tries = 0;
				dispatch_fsm(GuardEvent::RecoveryOk, us);
			} else if (++recovery_tries >= 3) {
				dispatch_fsm(GuardEvent::FatalFault, us);
			}
			vTaskDelay(pdMS_TO_TICKS(50));
		} else {
			vTaskDelay(pdMS_TO_TICKS(50));
		}
	}
}


extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
if (huart->Instance == USART2) {
	g_uart_rx_buf.push_from_isr(g_rx_byte);
	HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1);

	if (g_cli_handle != nullptr) {
		BaseType_t woken = pdFALSE;
		vTaskNotifyGiveFromISR(g_cli_handle, &woken);
		portYIELD_FROM_ISR(woken);
	}
}
}

static void send_str(const char *s) {
HAL_UART_Transmit(&huart2, reinterpret_cast<const uint8_t*>(s),
		static_cast<uint16_t>(std::strlen(s)), 100);
}

static void handle_line(const char *line) {
if (std::strcmp(line, "help") == 0) {
	send_str("cmds: help, status, mem, crash_test\r\n");
} else if (std::strcmp(line, "status") == 0) {
	char out[192];
	xSemaphoreTake(g_fsm_mutex, portMAX_DELAY);
	const GuardState st = g_fsm.state();
	const uint32_t tr = g_fsm.transitions();
	const uint32_t last_us = g_last_step_us;
	xSemaphoreGive(g_fsm_mutex);

	std::snprintf(out, sizeof(out),
			"state=%s tr=%lu step_us=%lu spi_ok=%lu spi_err=%lu max_spi_us=%lu i2c_err=%lu i2c_rec=%lu q_full=%lu\r\n",
			state_name(st),
			static_cast<unsigned long>(tr),
			static_cast<unsigned long>(last_us),
			static_cast<unsigned long>(g_bus_stats.spi_ok),
			static_cast<unsigned long>(g_bus_stats.spi_mismatch),
			static_cast<unsigned long>(g_replay_stats.max_spi_us),
			static_cast<unsigned long>(g_bus_stats.i2c_nack_or_err),
			static_cast<unsigned long>(g_bus_stats.i2c_recoveries),
			static_cast<unsigned long>(g_replay_stats.nack_queue_full));
	send_str(out);
} else if (std::strcmp(line, "stream_on") == 0
		|| std::strcmp(line, "stream_off") == 0
		|| std::strcmp(line, "bus_err") == 0) {
	GuardEvent ev = GuardEvent::StartStream;
	if (std::strcmp(line, "stream_off") == 0)
		ev = GuardEvent::StopStream;
	if (std::strcmp(line, "bus_err") == 0)
		ev = GuardEvent::BusError;

	uint32_t us = 0;
	const bool ok = dispatch_fsm(ev, us);
	char out[96];
	std::snprintf(out, sizeof(out), "%s -> state=%s elapsed_us=%lu\r\n",
			ok ? "OK" : "IGNORED", state_name(g_fsm.state()),
			static_cast<unsigned long>(us));
	send_str(out);
} else if (std::strcmp(line, "i2c_probe") == 0) {
	g_i2c_probe_req.store(true);
	send_str("OK -> i2c_probe queued\r\n");
}
}

static void handle_binary_frame(const uint8_t raw[9]) {
const uint16_t seq = static_cast<uint16_t>(raw[2])
		| (static_cast<uint16_t>(raw[3]) << 8);
const int16_t sample = static_cast<int16_t>(static_cast<uint16_t>(raw[4])
		| (static_cast<uint16_t>(raw[5]) << 8));
const uint8_t cmd_raw = raw[6];
const uint16_t rx_crc = static_cast<uint16_t>(raw[7])
		| (static_cast<uint16_t>(raw[8]) << 8);

char resp[64];
if (crc16_ccitt(&raw[2], 5) != rx_crc) {
	++g_replay_stats.nack_crc;
	std::snprintf(resp, sizeof(resp), "NACK %u CRC\r\n", seq);
	send_str(resp);
	return;
}


const UBaseType_t used = uxQueueMessagesWaiting(g_replay_q);
if (used >= kHighWatermark && !g_backpressure_active) {
	uint32_t us = 0;
	g_backpressure_active = true;
	dispatch_fsm(GuardEvent::QueueHigh, us);
}

const ReplayFrame frame { seq, sample, static_cast<ReplayFaultCmd>(cmd_raw) };
if (xQueueSend(g_replay_q, &frame, 0) != pdTRUE) {
	++g_replay_stats.nack_queue_full;
	std::snprintf(resp, sizeof(resp), "NACK %u QUEUE_FULL\r\n", seq);
	send_str(resp);
	return;
}

++g_replay_stats.ack_count;
std::snprintf(resp, sizeof(resp), "ACK %u\r\n", seq);
send_str(resp);
}


static void cli_task(void*) {
char line[64];
std::size_t idx = 0;

uint8_t bin_buf[9];
std::size_t bin_idx = 0;

send_str("BOOT OK (FreeRTOS CLI)\r\n");
HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1);

for (;;) {
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

	uint8_t ch = 0;
	while (g_uart_rx_buf.pop(ch)) {
		if (bin_idx > 0 || (idx == 0 && ch == 0xA5)) {
			if (bin_idx == 1 && ch != 0x5A) {
				bin_idx = 0;
				continue;
			}
			bin_buf[bin_idx++] = ch;
			if (bin_idx == sizeof(bin_buf)) {
				handle_binary_frame(bin_buf);
				bin_idx = 0;
			}
			continue;
		}

		if (ch == '\r' || ch == '\n') {
			if (idx > 0) {
				line[idx] = '\0';
				handle_line(line);
				idx = 0;
			}
		} else if (idx < sizeof(line) - 1) {
			line[idx++] = static_cast<char>(ch);
		}
	}
}
}


static void supervisor_task(void*) {
TickType_t last_wake = xTaskGetTickCount();
for (;;) {
	vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
	const UBaseType_t wm = uxTaskGetStackHighWaterMark(nullptr);
	(void) wm;
}
}

void app_main(void) {


xTaskCreateStatic(bus_engine_task, "bus", 256, nullptr,
tskIDLE_PRIORITY + 2, g_bus_stack, &g_bus_tcb);

xTaskCreateStatic(supervisor_task, "sup", 192, nullptr,
tskIDLE_PRIORITY + 1, g_sup_stack, &g_sup_tcb);
CycleCounter::init();
g_fsm_mutex = xSemaphoreCreateMutexStatic(&g_fsm_mutex_buf);
g_replay_q = xQueueCreateStatic(kReplayQueueLen, sizeof(ReplayFrame),
		g_replay_q_storage, &g_replay_q_buf);
uint32_t boot_us = 0;
dispatch_fsm(GuardEvent::BootDone, boot_us);
g_cli_handle = xTaskCreateStatic(cli_task, "cli", 256, nullptr,
tskIDLE_PRIORITY + 3, g_cli_stack, &g_cli_tcb);
vTaskStartScheduler();
}

