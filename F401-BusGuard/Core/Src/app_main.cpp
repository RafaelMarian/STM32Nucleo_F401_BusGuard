#include "app_main.hpp"
#include "main.h"

extern "C" UART_HandleTypeDef huart2;
void app_main(void) {
	const char msg[] = "BOOT OK (C++ bridge)\r\n";
	HAL_UART_Transmit(&huart2, reinterpret_cast<const uint8_t*>(msg),sizeof(msg) - 1, 100);
	while (1) {

	}
}
