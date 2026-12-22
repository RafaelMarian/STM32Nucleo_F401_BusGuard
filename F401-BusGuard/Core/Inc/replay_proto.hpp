#pragma once
#include <cstdint>
#include <cstddef>

enum class ReplayFaultCmd : uint8_t {
    None         = 0,
    BadCrc       = 1,
    SpiBurst     = 2,
    I2cProbe     = 3,
    Backpressure = 4,
    HardFault    = 5
};

struct ReplayFrame {
    uint16_t seq;
    int16_t  sample_i16;
    ReplayFaultCmd cmd;
};

struct ReplayStats {
    uint32_t ack_count       = 0;
    uint32_t nack_crc        = 0;
    uint32_t nack_queue_full = 0;
    uint32_t nack_bus_err    = 0;
    uint32_t max_spi_us      = 0;
};
