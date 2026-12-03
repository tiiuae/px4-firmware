/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */

#include "pwm.hpp"
#include "pwm_defaults.hpp"

#include <errno.h>
#include <inttypes.h>
#include <board_config.h>
#include <nuttx/irq.h>
#include <px4_arch/io_timer.h>
#include <px4_platform_common/log.h>
#include <arm_internal.h>
#include <imxrt_rgpio.h>
#include <imxrt_clockconfig.h>
#include <hardware/imxrt_ccm.h>
#include <hardware/imxrt_flexpwm.h>

#if !defined(CONFIG_ARCH_CHIP_MIMXRT1189CVM8C) || !defined(CONFIG_BOARD_PWM_FREQ)
#error "prodtest PWM currently supports the RT1189 board timer clock only"
#endif

namespace prodtest
{
namespace
{
// First-stage group contains PWM1 only. The physical mapping belongs to the board.
constexpr unsigned Channel = 0;
constexpr auto PwmPin = GPIO_FMU_PWM1;
constexpr auto LowPin = GPIO_FMU_PWM1_GPIO;
constexpr unsigned CounterHz = CONFIG_BOARD_PWM_FREQ;
constexpr unsigned PeriodTicks = CounterHz / PwmDefaultRateHz;
// Match the bank descriptors and address calculations in NuttX's
// arch/arm/src/imxrt/imxrt_iomuxc_ver3.c (g_bank and imxrt_iomux_*reg).
constexpr uintptr_t IomuxMainMuxOffset = 0x010u;
constexpr uintptr_t IomuxAonMuxOffset = 0x000u;
constexpr uintptr_t IomuxMainPadDelta = 0x248u;
constexpr uintptr_t IomuxAonPadDelta = 0x074u;
constexpr uintptr_t IomuxMainDaisyOffset = 0x4a0u;
constexpr uintptr_t IomuxAonDaisyOffset = 0x0e8u;
constexpr uintptr_t IomuxRegisterStride = 4u;

static_assert(PeriodTicks > 0 && PeriodTicks <= UINT16_MAX, "PWM period exceeds timer capacity");
static_assert((uint64_t(PwmMaxPulseUs) * CounterHz + 500000) / 1000000 < PeriodTicks,
	      "PWM period must leave low time at the maximum test width");

// Only registers changed by this adapter are saved. Status flags, other
// submodules, fault-channel settings and the neighboring PWM_B compare are untouched.
constexpr unsigned SavedOffsets[] = {
	IMXRT_FLEXPWM_SM0INIT_OFFSET, IMXRT_FLEXPWM_SM0CTRL2_OFFSET,
	IMXRT_FLEXPWM_SM0CTRL_OFFSET, IMXRT_FLEXPWM_SM0VAL1_OFFSET,
	IMXRT_FLEXPWM_SM0VAL2_OFFSET, IMXRT_FLEXPWM_SM0VAL3_OFFSET,
	IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET,
	IMXRT_FLEXPWM_SM0FRCTRL_OFFSET, IMXRT_FLEXPWM_SM0OCTRL_OFFSET,
	IMXRT_FLEXPWM_SM0DISMAP0_OFFSET, IMXRT_FLEXPWM_SM0DISMAP1_OFFSET,
};

struct SavedState {
	bool captured{false};
	uint32_t mux{0};
	uint32_t pad{0};
	uint32_t direction{0};
	uint32_t output{0};
	uint32_t daisy[2] {};
	uint16_t registers[sizeof(SavedOffsets) / sizeof(SavedOffsets[0])] {};
	uint16_t mctrl{0};
	uint16_t outen{0};
	uint16_t mask{0};
	uint16_t dtsrcsel{0};
} saved;

bool owned{false};
bool running{false};

const auto &channel = timer_io_channels[Channel];

uintptr_t base() { return io_timers[channel.timer_index].base; }
uintptr_t sm() { return base() + channel.sub_module * (IMXRT_FLEXPWM_SM1CNT_OFFSET - IMXRT_FLEXPWM_SM0CNT_OFFSET); }
unsigned bit() { return 1u << channel.sub_module; }
unsigned output_bit() { return OUTEN_PWMA_EN(bit()); }
unsigned source_select_mask()
{
	constexpr unsigned fields = DTSRCSEL_SM0SEL45_MASK | DTSRCSEL_SM0SEL23_MASK;
	constexpr unsigned stride = DTSRCSEL_SM1SEL45_SHIFT - DTSRCSEL_SM0SEL45_SHIFT;
	return fields << (channel.sub_module * stride);
}

unsigned gpio_port() { return (IMXRT_PINSET_GPIO(LowPin) & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT; }
unsigned gpio_bit() { return 1u << ((IMXRT_PINSET_GPIO(LowPin) & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT); }

// RT1180 IOMUX_VER3 layout, matching imxrt_iomuxc_ver3.c. The board pinset
// supplies bank/index; there are no hardcoded pad or GPIO port addresses.
uintptr_t mux_address()
{
	const uint32_t cfg = IMXRT_PINSET_PADCFG(PwmPin);
	const bool aon = IMXRT_PADCFG_PADBANK(cfg) == IMXRT_PADCFG_BANK_AON;
	return (aon ? IMXRT_IOMUXC_AON_BASE : IMXRT_IOMUXC_WKUP_BASE) +
		       (aon ? IomuxAonMuxOffset : IomuxMainMuxOffset) + IMXRT_PADCFG_PADIDX(cfg) * IomuxRegisterStride;
}

uintptr_t pad_address()
{
	return mux_address() + (IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(PwmPin)) ==
				       IMXRT_PADCFG_BANK_AON ? IomuxAonPadDelta : IomuxMainPadDelta);
}

uintptr_t daisy_address(uint64_t pin)
{
	const uint32_t cfg = IMXRT_PINSET_PADCFG(pin);

	if (IMXRT_PADCFG_DSYIDX(cfg) == IMXRT_PADCFG_NO_DSYIDX) { return 0; }

	const bool aon = IMXRT_PADCFG_DSYBANK(cfg) == IMXRT_PADCFG_BANK_AON;
	return (aon ? IMXRT_IOMUXC_AON_BASE : IMXRT_IOMUXC_WKUP_BASE) +
		       (aon ? IomuxAonDaisyOffset : IomuxMainDaisyOffset) + IMXRT_PADCFG_DSYIDX(cfg) * IomuxRegisterStride;
}

void mctrl(unsigned clear, unsigned set)
{
	modifyreg16(base() + IMXRT_FLEXPWM_MCTRL_OFFSET, clear, set);
}

int hold_low()
{
	// Preload GPIO before changing the mux: never expose a stale high latch.
	imxrt_gpio_write(LowPin, false);
	modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), 0, gpio_bit());
	const int ret = imxrt_config_gpio(LowPin);
	modifyreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET, output_bit(), 0);
	mctrl(MCTRL_RUN(bit()) | MCTRL_LDOK(bit()), MCTRL_CLDOK(bit()));
	running = false;
	return ret;
}

int reserve()
{
	if (io_timer_validate_channel_index(Channel) != 0 || channel.gpio_out != PwmPin ||
	    channel.gpio_portpin != LowPin || channel.val_offset != PWMA_VAL || gpio_port() >= IMXRT_GPIO_NPORTS ||
	    IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(PwmPin)) != IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(LowPin)) ||
	    IMXRT_PADCFG_PADIDX(IMXRT_PINSET_PADCFG(PwmPin)) != IMXRT_PADCFG_PADIDX(IMXRT_PINSET_PADCFG(LowPin))) {
		return -EINVAL;
	}

	// Changing the period affects both outputs of this submodule. Even another
	// PWMOut allocation is a conflict: the allocator itself permits same-mode reuse.
	for (unsigned i = 0; i < MAX_TIMER_IO_CHANNELS; ++i) {
		if (io_timer_validate_channel_index(i) == 0 &&
		    io_timers[timer_io_channels[i].timer_index].base == base() &&
		    timer_io_channels[i].sub_module == channel.sub_module &&
		    io_timer_get_channel_mode(i) != IOTimerChanMode_NotUsed && !(owned && i == Channel)) {
			return -EBUSY;
		}
	}

	if (owned) {
		return io_timer_get_channel_mode(Channel) == IOTimerChanMode_PWMOut ? 0 : -EBUSY;
	}

	int gate;

	switch (base()) {
	case IMXRT_FLEXPWM1_BASE: gate = CCM_LPCG_PWM1; break;
	case IMXRT_FLEXPWM2_BASE: gate = CCM_LPCG_PWM2; break;
	default: return -ENOTSUP;
	}

	int ret = imxrt_ccm_gate_on(gate, true);

	if (ret < 0) { return ret; }

	const auto control = getreg16(base() + IMXRT_FLEXPWM_MCTRL_OFFSET);
	const auto outputs = getreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET);

	if ((control & (MCTRL_RUN(bit()) | MCTRL_LDOK(bit()))) ||
	    (outputs & (OUTEN_PWMA_EN(bit()) | OUTEN_PWMB_EN(bit()) | OUTEN_PWMX_EN(bit())))) {
		return -EBUSY;
	}

	ret = io_timer_allocate_timer(channel.timer_index, IOTimerChanMode_PWMOut);

	if (ret < 0) { return ret; }

	ret = io_timer_allocate_channel(Channel, IOTimerChanMode_PWMOut);

	if (ret < 0) {
		io_timer_unallocate_timer(channel.timer_index);
		return ret;
	}

	owned = true;
	return 0;
}

void capture()
{
	saved.mux = getreg32(mux_address());
	saved.pad = getreg32(pad_address());
	saved.direction = getreg32(IMXRT_GPIO_PDDR(gpio_port())) & gpio_bit();
	saved.output = getreg32(IMXRT_GPIO_PDOR(gpio_port())) & gpio_bit();
	saved.daisy[0] = daisy_address(PwmPin) ? getreg32(daisy_address(PwmPin)) : 0;
	saved.daisy[1] = daisy_address(LowPin) ? getreg32(daisy_address(LowPin)) : 0;

	for (unsigned i = 0; i < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++i) {
		saved.registers[i] = getreg16(sm() + SavedOffsets[i]);
	}

	saved.mctrl = getreg16(base() + IMXRT_FLEXPWM_MCTRL_OFFSET);
	saved.outen = getreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET);
	saved.mask = getreg16(base() + IMXRT_FLEXPWM_MASK_OFFSET);
	saved.dtsrcsel = getreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET);
	saved.captured = true;
}

int restore()
{
	const int ret = hold_low();

	for (unsigned i = 0; i < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++i) {
		putreg16(saved.registers[i], sm() + SavedOffsets[i]);
	}

	const unsigned select_mask = source_select_mask();
	modifyreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET, select_mask, saved.dtsrcsel & select_mask);
	modifyreg16(base() + IMXRT_FLEXPWM_MASK_OFFSET, MASK_MASKA(bit()), saved.mask & MASK_MASKA(bit()));
	modifyreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET, output_bit(), saved.outen & output_bit());
	mctrl(MCTRL_RUN(bit()) | MCTRL_LDOK(bit()) | MCTRL_IPOL(bit()),
	      MCTRL_CLDOK(bit()) | (saved.mctrl & (MCTRL_RUN(bit()) | MCTRL_IPOL(bit()))));
	modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), gpio_bit(), 0);
	imxrt_gpio_write(LowPin, saved.output != 0);
	putreg32(saved.pad, pad_address());
	if (daisy_address(PwmPin)) { putreg32(saved.daisy[0], daisy_address(PwmPin)); }
	if (daisy_address(LowPin)) { putreg32(saved.daisy[1], daisy_address(LowPin)); }
	modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), gpio_bit(), saved.direction);
	putreg32(saved.mux, mux_address());
	return ret;
}

int set_width(unsigned pulse_us)
{
	int ret = 0;

	if (!running) {
		ret = hold_low();

		if (ret < 0) { return ret; }

		putreg16(SMCTRL2_CLK_SEL_EXT_CLK | SMCTRL2_DBGEN | SMCTRL2_INDEP,
			 sm() + IMXRT_FLEXPWM_SM0CTRL2_OFFSET);
		putreg16(SMCTRL_PRSC_DIV16 | SMCTRL_FULL | SMCTRL_LDMOD, sm() + IMXRT_FLEXPWM_SM0CTRL_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0INIT_OFFSET);
		putreg16(PeriodTicks - 1, sm() + IMXRT_FLEXPWM_SM0VAL1_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0VAL2_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0FRCTRL_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0OCTRL_OFFSET);
		// No external fault input is part of this pin-level production test.
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0DISMAP0_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0DISMAP1_OFFSET);
		modifyreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET, source_select_mask(), 0);
		modifyreg16(base() + IMXRT_FLEXPWM_MASK_OFFSET, MASK_MASKA(bit()), 0);
		mctrl(MCTRL_IPOL(bit()), 0);
	}

	// RM 67.5.10/67.5.12: A rises at VAL2+1 and falls at VAL3+1. Their
	// difference is the high time, including the one-counter-tick case.
	const uint16_t ticks = (uint64_t(pulse_us) * CounterHz + 500000) / 1000000;
	mctrl(MCTRL_LDOK(bit()), MCTRL_CLDOK(bit()));
	putreg16(ticks, sm() + IMXRT_FLEXPWM_SM0VAL3_OFFSET);
	ret = getreg16(sm() + IMXRT_FLEXPWM_SM0VAL3_OFFSET) == ticks ? 0 : -EIO;
	mctrl(0, MCTRL_LDOK(bit()));

	if (ret == 0 && !running) {
		// Load initial buffered values immediately while stopped, then use
		// normal full-cycle reloads for subsequent width changes (RM 67.3.3.12).
		modifyreg16(sm() + IMXRT_FLEXPWM_SM0CTRL_OFFSET, SMCTRL_LDMOD, 0);
		mctrl(0, MCTRL_RUN(bit()));
		modifyreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET, 0, output_bit());
		ret = imxrt_config_gpio(PwmPin);
	}

	if (ret == 0) { running = true; }

	if (ret < 0) { hold_low(); }

	return ret;
}
}

int pwm_apply(unsigned pulse_us, bool restore_original)
{
	// Validate before touching hardware, including callers other than the CLI.
	if (pulse_us > PwmMaxPulseUs) { return -EINVAL; }

	const irqstate_t flags = enter_critical_section();
	int ret = reserve();
	bool first = false;

	if (ret == 0) {
		first = !saved.captured;

		if (first) { capture(); }

		if (restore_original) {
			ret = restore();

		} else if (pulse_us == 0) {
			ret = hold_low();

		} else {
			ret = set_width(pulse_us);
		}
	}

	leave_critical_section(flags);

	if (first) {
		// Keep writes shorter than the firmware raw-log buffer. Never print under IRQ lock.
		PX4_INFO_RAW("prodtest pwm: saved PWM1 mux=0x%08" PRIx32 ", pad=0x%08" PRIx32 "\n", saved.mux, saved.pad);
		PX4_INFO_RAW("prodtest pwm: saved GPIO direction=%u, output=%u\n",
			    unsigned(saved.direction != 0), unsigned(saved.output != 0));
		PX4_INFO_RAW("prodtest pwm: saved timer mctrl=0x%04x, outen=0x%04x\n", saved.mctrl, saved.outen);
		PX4_INFO_RAW("prodtest pwm: saved daisy=%" PRIu32 ",%" PRIu32 ", mask=0x%04x, dtsrc=0x%04x\n",
			    saved.daisy[0], saved.daisy[1], saved.mask, saved.dtsrcsel);

		for (unsigned i = 0; i < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++i) {
			PX4_INFO_RAW("prodtest pwm: saved SM register +0x%02x=0x%04x\n", SavedOffsets[i], saved.registers[i]);
		}
	}

	return ret;
}
}
