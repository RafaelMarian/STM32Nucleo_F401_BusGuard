#include "bus_engine.hpp"
#include "cycle_counter.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "spi.h"
#include "i2c.h"
#include <cstring>

static TaskHandle_t g_bus_waiter = nullptr;
static volatile bool g_i2c_err = false;

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
	if (hspi->Instance == SPI2 && g_bus_waiter != nullptr) {
		BaseType_t woken = pdFALSE;
		vTaskNotifyGiveFromISR(g_bus_waiter, &woken);
		portYIELD_FROM_ISR(woken);
	}
}

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) {
	if (hi2c->Instance == I2C1 && g_bus_waiter != nullptr) {
		g_i2c_err = false;
		BaseType_t woken = pdFALSE;
		vTaskNotifyGiveFromISR(g_bus_waiter, &woken);
		portYIELD_FROM_ISR(woken);
	}
}

extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
	if (hi2c->Instance == I2C1 && g_bus_waiter != nullptr) {
		g_i2c_err = true;
		BaseType_t woken = pdFALSE;
		vTaskNotifyGiveFromISR(g_bus_waiter, &woken);
		portYIELD_FROM_ISR(woken);
	}
}

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
	uint16_t crc = 0xFFFFU;
	for (size_t i = 0; i < len; ++i) {
		crc ^= static_cast<uint16_t>(data[i]) << 8;
		for (int b = 0; b < 8; ++b) {
			crc = (crc & 0x8000U) ?
					static_cast<uint16_t>((crc << 1) ^ 0x1021U) :
					static_cast<uint16_t>(crc << 1);
		}
	}
	return crc;
}

bool spi_loopback_check(uint8_t *tx, uint8_t *rx, size_t len, BusStats &stats) {
	if (len < 4)
		return false;

	const uint16_t crc = crc16_ccitt(tx, len - 2);
	tx[len - 2] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
	tx[len - 1] = static_cast<uint8_t>(crc & 0xFFU);
	std::memset(rx, 0, len);

	g_bus_waiter = xTaskGetCurrentTaskHandle();
	xTaskNotifyStateClear(nullptr);

	const uint32_t t0 = CycleCounter::now();
	if (HAL_SPI_TransmitReceive_IT(&hspi2, tx, rx, static_cast<uint16_t>(len))
			!= HAL_OK) {
		++stats.spi_mismatch;
		return false;
	}

	const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
	const uint32_t t1 = CycleCounter::now();
	stats.last_spi_us = CycleCounter::elapsed_us(t0, t1);

	if (notified == 0 || std::memcmp(tx, rx, len) != 0) {
		++stats.spi_mismatch;
		return false;
	}

	const uint16_t rx_crc = crc16_ccitt(rx, len - 2);
	const uint16_t recv_crc = (static_cast<uint16_t>(rx[len - 2]) << 8)
			| rx[len - 1];
	if (rx_crc != recv_crc) {
		++stats.spi_mismatch;
		return false;
	}

	++stats.spi_ok;
	return true;
}

bool i2c_probe_with_recovery(uint8_t dev_addr_7bit, uint8_t retries,
		BusStats &stats) {
	uint8_t dummy = 0x00;
	g_bus_waiter = xTaskGetCurrentTaskHandle();

	for (uint8_t attempt = 0; attempt <= retries; ++attempt) {
		g_i2c_err = false;
		xTaskNotifyStateClear(nullptr);

		if (HAL_I2C_Master_Transmit_IT(&hi2c1,
				static_cast<uint16_t>(dev_addr_7bit << 1), &dummy, 1)
				== HAL_OK) {
			const uint32_t notified = ulTaskNotifyTake(pdTRUE,
					pdMS_TO_TICKS(20));
			if (notified > 0 && !g_i2c_err) {
				return true;
			}
		}
		++stats.i2c_nack_or_err;
		HAL_I2C_DeInit(&hi2c1);
		HAL_I2C_Init(&hi2c1);
		++stats.i2c_recoveries;
	}
	return false;
}
