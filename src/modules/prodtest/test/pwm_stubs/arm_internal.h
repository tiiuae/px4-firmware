#pragma once
#include <stdint.h>
uint16_t getreg16(uintptr_t);
uint32_t getreg32(uintptr_t);
void putreg16(uint16_t, uintptr_t);
void putreg32(uint32_t, uintptr_t);
void modifyreg16(uintptr_t, uint16_t, uint16_t);
void modifyreg32(uintptr_t, uint32_t, uint32_t);
