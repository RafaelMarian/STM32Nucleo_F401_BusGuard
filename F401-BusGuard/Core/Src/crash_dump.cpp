#include "crash_dump.hpp"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cstdio>
__attribute__((section(".noinit"),aligned(4))) CrashDump g_crash_dump;
extern "C" UART_HandleTypeDef huart2;
extern "C" void HardFault_Handler_C(uint32_t *sp) {
	g_crash_dump.magic = CrashDump::kMagic;
	g_crash_dump.r0 = sp[0];
	g_crash_dump.r1 = sp[1];
	g_crash_dump.r2 = sp[2];
	g_crash_dump.r3 = sp[3];
	g_crash_dump.r12 = sp[4];
	g_crash_dump.lr = sp[5];
	g_crash_dump.pc = sp[6];
	g_crash_dump.psr = sp[7];
	g_crash_dump.cfsr = SCB->CFSR;
	g_crash_dump.hfst = SCB->HFSR;
	g_crash_dump.fault_mode = 1;

	NVIC_SystemReset();
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask,
		char *pcTaskName) {
	(void) xTask;
	(void) pcTaskName;
	g_crash_dump.magic = CrashDump::kMagic;
	g_crash_dump.cfsr = SCB->CFSR;
	g_crash_dump.hfst = SCB->HFSR;
	g_crash_dump.fault_mode = 2;
	NVIC_SystemReset();
}

