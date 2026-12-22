#pragma once
#include <cstddef>
#include <cstdint>
struct BusStats {
	uint32_t spi_ok = 0;
	uint32_t spi_mismatch = 0;
	uint32_t i2c_nack_or_err = 0;
	uint32_t i2c_recoveries = 0;
	uint32_t last_spi_us = 0;
};
uint16_t crc16_ccitt(const uint8_t *data, size_t len);
bool spi_loopback_check(uint8_t* tx, uint8_t*rx, size_t len, BusStats& stats);
bool i2c_probe_with_recovery(uint8_t dev_addr_7bit, uint8_t retries, BusStats& stats);

