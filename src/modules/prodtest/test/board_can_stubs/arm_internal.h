#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint32_t getreg32(uintptr_t address);
void putreg32(uint32_t value, uintptr_t address);
void modifyreg32(uintptr_t address, uint32_t clearbits, uint32_t setbits);
#ifdef __cplusplus
}
#endif
