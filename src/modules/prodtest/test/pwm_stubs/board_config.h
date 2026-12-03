#pragma once
#include <imxrt_rgpio.h>
// Match the real board's packed RT1180 pinsets, using the real pinmux macros.
#define GPIO_FMU_PWM1 IOMUX_PIN(IOMUXC_PAD_GPIO_AD_00_FLEXPWM1_PWMA00, IOMUXC_PAD_DSE, 0)
#define GPIO_FMU_PWM1_GPIO IOMUX_GPIO(IOMUXC_PAD_GPIO_AD_00_GPIO4_IO00, IOMUXC_PAD_DSE, GPIO_OUTPUT | GPIO_OUTPUT_ZERO | GPIO_PORT4 | GPIO_PIN0)
