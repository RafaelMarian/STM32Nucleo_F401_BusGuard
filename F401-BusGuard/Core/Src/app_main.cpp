#include "app_main.hpp"
#include "ring_buffer.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "cycle_counter.hpp"
#include "bus_guard_fsm.hpp"
#include "bus_engine.hpp"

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

static void bus_engine_task(void*) {
	alignas(4) static uint8_t tx_buf[16] = { 0xAA, 0x55, 0x01, 0x02, 0x03, 0x04,
			0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x00, 0x00 };
	alignas(4) static uint8_t rx_buf[16] = { 0 };
	uint8_t recovery_tries = 0;
	for (;;) {
		xSemaphoreTake(g_fsm_mutex, portMAX_DELAY);
		const GuardState st = g_fsm.state();
		xSemaphoreGive(g_fsm_mutex);
		if (st == GuardState::Streaming) {
			recovery_tries = 0;
			tx_buf[2]++;
			spi_loopback_check(tx_buf, rx_buf, sizeof(tx_buf), g_bus_stats);

			if (g_i2c_probe_req.exchange(false)) {
				uint32_t us = 0;
				if (!i2c_probe_with_recovery(0x50, 1, g_bus_stats)) {
					dispatch_fsm(GuardEvent::BusError, us);
				}
			}
			vTaskDelay(pdMS_TO_TICKS(100));
		} else if (st == GuardState::BusRecovery) {
			uint32_t us = 0;
			HAL_I2C_DeInit (&hi2c1);
			if (HAL_I2C_Init(&hi2c1) == HAL_OK) {
				++g_bus_stats.i2c_recoveries;
				recovery_tries = 0;
				dispatch_fsm(GuardEvent::RecoveryOk, us);
			} else if (++recovery_tries >= 3) {
				dispatch_fsm(GuardEvent::FatalFault, us);
			}
			vTaskDelay(pdMS_TO_TICKS(100));
		} else {
			vTaskDelay(pdMS_TO_TICKS(50));
		}
	}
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
		char out[96];
		xSemaphoreTake(g_fsm_mutex, portMAX_DELAY);
		std::snprintf(out, sizeof(out),
				"state=%s transitions=%lu last_us=%lu uart_drops=0\r\n",
				state_name(g_fsm.state()),
				static_cast<unsigned long>(g_fsm.transitions()),
				static_cast<unsigned long>(g_last_step_us));
		xSemaphoreGive(g_fsm_mutex);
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
	}else if (std::strcmp(line, "i2c_probe") == 0) {
	    g_i2c_probe_req.store(true);
	    send_str("OK -> i2c_probe queued\r\n");
	}
}

static void cli_task(void*) {
	char line[64];
	std::size_t idx = 0;

	send_str("BOOT OK (FreeRTOS CLI)\r\n");
	HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1);

	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

		uint8_t ch = 0;
		while (g_uart_rx_buf.pop(ch)) {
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
	g_cli_handle = xTaskCreateStatic(cli_task, "cli", 256, nullptr,
	tskIDLE_PRIORITY + 2, g_cli_stack, &g_cli_tcb);

	xTaskCreateStatic(
	    bus_engine_task, "bus", 256, nullptr, tskIDLE_PRIORITY + 2,
	    g_bus_stack, &g_bus_tcb);

	xTaskCreateStatic(supervisor_task, "sup", 192, nullptr,
	tskIDLE_PRIORITY + 1, g_sup_stack, &g_sup_tcb);
	CycleCounter::init();
	g_fsm_mutex = xSemaphoreCreateMutexStatic(&g_fsm_mutex_buf);
	uint32_t boot_us = 0;
	dispatch_fsm(GuardEvent::BootDone, boot_us);
	vTaskStartScheduler();
}

