#pragma once
using irqstate_t = unsigned;
irqstate_t enter_critical_section();
void leave_critical_section(irqstate_t);
