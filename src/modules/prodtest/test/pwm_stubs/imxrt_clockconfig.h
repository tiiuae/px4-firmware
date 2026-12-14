#pragma once
#include <stdint.h>
int imxrt_ccm_gate_on(int gate, bool enabled);
int imxrt_get_rootclock(uint32_t clkroot, uint32_t *frequency);
