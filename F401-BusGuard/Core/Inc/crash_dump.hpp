#pragma once
#include <cstdint>
struct CrashDump{
	static constexpr uint32_t kMagic = 0xDEADBEEF;
	uint32_t magic;
	uint32_t reset_count;
	uint32_t r0;
	uint32_t r1;
	uint32_t r2;
	uint32_t r3;
	uint32_t r12;
	uint32_t lr;
	uint32_t pc;
	uint32_t psr;
	uint32_t cfsr;
	uint32_t hfst;
	uint32_t fault_mode;
};

#ifdef __cplusplus
extern "C" {
#endif

extern CrashDump g_crash_dump;

#ifdef __cplusplus
}
#endif
