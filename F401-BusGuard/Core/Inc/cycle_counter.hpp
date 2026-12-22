#pragma once
#include "stm32f4xx.h"
#include <cstdint>
class CycleCounter {
public:
	static void init() {
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CYCCNT = 0;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	}
	static uint32_t now() {
		return DWT->CYCCNT;
	}
	static uint32_t elapsed_us(uint32_t start, uint32_t end) {
		const uint32_t cycles = end - start;
		return cycles / (SystemCoreClock / 1000000U);
	}
};
