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
constexpr unsigned CounterHz = CONFIG_BOARD_PWM_FREQ;
constexpr unsigned PeriodTicks = CounterHz / PwmDefaultRateHz;
constexpr unsigned SubmoduleCount = 4; // FlexPWM SM0 through SM3.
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

// Save the registers changed by this adapter, including both A and B compares.
// Status flags, unused submodules and peripheral fault-channel settings are untouched.
constexpr unsigned SavedOffsets[] = {
	IMXRT_FLEXPWM_SM0INIT_OFFSET, IMXRT_FLEXPWM_SM0CTRL2_OFFSET,
	IMXRT_FLEXPWM_SM0CTRL_OFFSET, IMXRT_FLEXPWM_SM0VAL1_OFFSET,
	IMXRT_FLEXPWM_SM0VAL2_OFFSET, IMXRT_FLEXPWM_SM0VAL3_OFFSET,
	IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET,
	IMXRT_FLEXPWM_SM0VAL4_OFFSET, IMXRT_FLEXPWM_SM0VAL5_OFFSET,
	IMXRT_FLEXPWM_SM0FRACVAL4_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL5_OFFSET,
	IMXRT_FLEXPWM_SM0FRCTRL_OFFSET, IMXRT_FLEXPWM_SM0OCTRL_OFFSET,
	IMXRT_FLEXPWM_SM0DISMAP0_OFFSET, IMXRT_FLEXPWM_SM0DISMAP1_OFFSET,
};

// Fixed arrays keep the adapter independent of C++ standard-library headers.
constexpr unsigned ZeroOffsets[] = {
	IMXRT_FLEXPWM_SM0VAL2_OFFSET, IMXRT_FLEXPWM_SM0VAL4_OFFSET,
	IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET,
	IMXRT_FLEXPWM_SM0FRACVAL4_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL5_OFFSET,
	IMXRT_FLEXPWM_SM0FRCTRL_OFFSET, IMXRT_FLEXPWM_SM0OCTRL_OFFSET,
	IMXRT_FLEXPWM_SM0DISMAP0_OFFSET, IMXRT_FLEXPWM_SM0DISMAP1_OFFSET,
};

struct SavedState {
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
};

bool owned{false};
bool running{false};
bool captured{false};

struct Output {
	unsigned index;
	uint64_t pwm_pin;
	uint64_t low_pin;
	SavedState saved{};

	const timer_io_channels_t &channel() const { return timer_io_channels[index]; }

	uintptr_t base() { return io_timers[channel().timer_index].base; }
	uintptr_t sm() { return base() + channel().sub_module * (IMXRT_FLEXPWM_SM1CNT_OFFSET - IMXRT_FLEXPWM_SM0CNT_OFFSET); }
	unsigned bit() { return 1u << channel().sub_module; }
	unsigned output_bit() { return channel().val_offset == PWMA_VAL ? OUTEN_PWMA_EN(bit()) : OUTEN_PWMB_EN(bit()); }
	unsigned mask_bit() { return channel().val_offset == PWMA_VAL ? MASK_MASKA(bit()) : MASK_MASKB(bit()); }
	/**
	 * Return the DTSRCSEL mask for both A/B source fields of this submodule.
	 */
	unsigned source_select_mask()
	{
		constexpr unsigned fields = DTSRCSEL_SM0SEL45_MASK | DTSRCSEL_SM0SEL23_MASK;
		constexpr unsigned stride = DTSRCSEL_SM1SEL45_SHIFT - DTSRCSEL_SM0SEL45_SHIFT;
		return fields << (channel().sub_module * stride);
	}

	unsigned gpio_port() { return (IMXRT_PINSET_GPIO(low_pin) & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT; }
	unsigned gpio_bit() { return 1u << ((IMXRT_PINSET_GPIO(low_pin) & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT); }

	// RT1180 IOMUX_VER3 layout, matching imxrt_iomuxc_ver3.c. The board pinset
	// supplies bank/index; there are no hardcoded pad or GPIO port addresses.
	/**
	 * Derive the pin mux register address from the board's packed RT1180 pinset.
	 */
	uintptr_t mux_address()
	{
		const uint32_t cfg = IMXRT_PINSET_PADCFG(pwm_pin);
		const bool aon = IMXRT_PADCFG_PADBANK(cfg) == IMXRT_PADCFG_BANK_AON;
		return (aon ? IMXRT_IOMUXC_AON_BASE : IMXRT_IOMUXC_WKUP_BASE) +
			       (aon ? IomuxAonMuxOffset : IomuxMainMuxOffset) + IMXRT_PADCFG_PADIDX(cfg) * IomuxRegisterStride;
	}

	/**
	 * Return the electrical pad-control register associated with this PWM pin.
	 */
	uintptr_t pad_address()
	{
		return mux_address() + (IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(pwm_pin)) ==
					       IMXRT_PADCFG_BANK_AON ? IomuxAonPadDelta : IomuxMainPadDelta);
	}

	/**
	 * Find the peripheral input-selection register for a packed pinset.
	 *
	 * @param pin Board-defined PWM or GPIO pinset; its daisy bank may differ
	 *            from its pad bank.
	 * @return Register address, or zero when no daisy selection is present.
	 */
	uintptr_t daisy_address(uint64_t pin)
	{
		const uint32_t cfg = IMXRT_PINSET_PADCFG(pin);

		if (IMXRT_PADCFG_DSYIDX(cfg) == IMXRT_PADCFG_NO_DSYIDX) { return 0; }

		const bool aon = IMXRT_PADCFG_DSYBANK(cfg) == IMXRT_PADCFG_BANK_AON;
		return (aon ? IMXRT_IOMUXC_AON_BASE : IMXRT_IOMUXC_WKUP_BASE) +
			       (aon ? IomuxAonDaisyOffset : IomuxMainDaisyOffset) + IMXRT_PADCFG_DSYIDX(cfg) * IomuxRegisterStride;
	}

	/**
	 * Modify selected MCTRL bits while preserving other submodules' fields.
	 */
	void mctrl(unsigned clear, unsigned set)
	{
		modifyreg16(base() + IMXRT_FLEXPWM_MCTRL_OFFSET, clear, set);
	}

	/**
	 * Drive this pin low as GPIO, disable its PWM output and stop its submodule.
	 *
	 * The paired output shares the stopped counter; callers operate on the whole
	 * owned group. Preload the GPIO latch before switching the pin mux.
	 *
	 * @return GPIO configuration result; timer shutdown is attempted even on error.
	 */
	int hold_low()
	{
		// Preload GPIO before changing the mux: never expose a stale high latch.
		imxrt_gpio_write(low_pin, false);
		modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), 0, gpio_bit());
		const int ret = imxrt_config_gpio(low_pin);
		modifyreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET, output_bit(), 0);
		mctrl(MCTRL_RUN(bit()) | MCTRL_LDOK(bit()), MCTRL_CLDOK(bit()));
		return ret;
	}

	/**
	 * Save this output's original pin settings and output enable/mask bits.
	 *
	 * Must run before any test pin or timer configuration is changed.
	 * @param timer Also capture shared submodule registers when this output is
	 *              the first member of its submodule.
	 */
	void capture(bool timer)
	{
		saved.mux = getreg32(mux_address());
		saved.pad = getreg32(pad_address());
		saved.direction = getreg32(IMXRT_GPIO_PDDR(gpio_port())) & gpio_bit();
		saved.output = getreg32(IMXRT_GPIO_PDOR(gpio_port())) & gpio_bit();
		saved.daisy[0] = daisy_address(pwm_pin) ? getreg32(daisy_address(pwm_pin)) : 0;
		saved.daisy[1] = daisy_address(low_pin) ? getreg32(daisy_address(low_pin)) : 0;

		saved.outen = getreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET);
		saved.mask = getreg16(base() + IMXRT_FLEXPWM_MASK_OFFSET);
		if (timer) {
			for (unsigned i = 0; i < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++i) {
				saved.registers[i] = getreg16(sm() + SavedOffsets[i]);
			}
			saved.mctrl = getreg16(base() + IMXRT_FLEXPWM_MCTRL_OFFSET);
			saved.dtsrcsel = getreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET);
		}
	}

	/**
	 * Restore the saved output control bits and, optionally, shared registers.
	 *
	 * Requires the group to be stopped and its pins disconnected from PWM.
	 * @param timer Restore shared registers only for the first output of the
	 *              submodule, matching capture().
	 */
	void restore_timer(bool timer)
	{
		if (timer) {
			for (unsigned i = 0; i < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++i) {
				putreg16(saved.registers[i], sm() + SavedOffsets[i]);
			}
			const unsigned select_mask = source_select_mask();
			modifyreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET, select_mask, saved.dtsrcsel & select_mask);
			mctrl(MCTRL_RUN(bit()) | MCTRL_LDOK(bit()) | MCTRL_IPOL(bit()),
			      MCTRL_CLDOK(bit()) | (saved.mctrl & (MCTRL_RUN(bit()) | MCTRL_IPOL(bit()))));
		}
		modifyreg16(base() + IMXRT_FLEXPWM_MASK_OFFSET, mask_bit(), saved.mask & mask_bit());
		modifyreg16(base() + IMXRT_FLEXPWM_OUTEN_OFFSET, output_bit(), saved.outen & output_bit());
	}

	/**
	 * Restore the saved mux, pad, daisy, GPIO latch and direction.
	 *
	 * Restore the mux last, after preparing the saved electrical and GPIO state.
	 * The resulting pin may be an input rather than an actively driven low output.
	 */
	void restore_pin()
	{
		modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), gpio_bit(), 0);
		imxrt_gpio_write(low_pin, saved.output != 0);
		putreg32(saved.pad, pad_address());
		if (daisy_address(pwm_pin)) { putreg32(saved.daisy[0], daisy_address(pwm_pin)); }
		if (daisy_address(low_pin)) { putreg32(saved.daisy[1], daisy_address(low_pin)); }
		modifyreg32(IMXRT_GPIO_PDDR(gpio_port()), gpio_bit(), saved.direction);
		putreg32(saved.mux, mux_address());
	}

	/**
	 * Configure the shared period and independent A/B mode while pins stay low.
	 *
	 * Call once per stopped submodule. Width compares are written separately
	 * before loading the initial values and starting the counter.
	 */
	void prepare_timer()
	{
		putreg16(SMCTRL2_CLK_SEL_EXT_CLK | SMCTRL2_DBGEN | SMCTRL2_INDEP,
			 sm() + IMXRT_FLEXPWM_SM0CTRL2_OFFSET);
		putreg16(SMCTRL_PRSC_DIV16 | SMCTRL_FULL | SMCTRL_LDMOD, sm() + IMXRT_FLEXPWM_SM0CTRL_OFFSET);
		putreg16(0, sm() + IMXRT_FLEXPWM_SM0INIT_OFFSET);
		putreg16(PeriodTicks - 1, sm() + IMXRT_FLEXPWM_SM0VAL1_OFFSET);
		for (unsigned offset : ZeroOffsets) {
			putreg16(0, sm() + offset);
		}
		// No external fault input is part of this pin-level production test.
		modifyreg16(base() + IMXRT_FLEXPWM_DTSRCSEL_OFFSET, source_select_mask(), 0);
		mctrl(MCTRL_IPOL(bit()), 0);
	}
};

// Physical pin selection always comes from board macros. A macro alone does
// not enable an output: only entries validated in timer_io_channels participate.
struct PinPair { uint64_t pwm; uint64_t gpio; };
constexpr PinPair BoardPins[] = {
	{GPIO_FMU_PWM1, GPIO_FMU_PWM1_GPIO},
	{GPIO_FMU_PWM2, GPIO_FMU_PWM2_GPIO},
	{GPIO_FMU_PWM3, GPIO_FMU_PWM3_GPIO},
	{GPIO_FMU_PWM4, GPIO_FMU_PWM4_GPIO},
#if DIRECT_PWM_OUTPUT_CHANNELS > 4
	{GPIO_FMU_PWM5, GPIO_FMU_PWM5_GPIO},
	{GPIO_FMU_PWM6, GPIO_FMU_PWM6_GPIO},
	{GPIO_FMU_PWM7, GPIO_FMU_PWM7_GPIO},
	{GPIO_FMU_PWM8, GPIO_FMU_PWM8_GPIO},
	{GPIO_FMU_PWM9, GPIO_FMU_PWM9_GPIO},
	{GPIO_FMU_PWM10, GPIO_FMU_PWM10_GPIO},
	{GPIO_FMU_PWM11, GPIO_FMU_PWM11_GPIO},
	{GPIO_FMU_PWM12, GPIO_FMU_PWM12_GPIO},
#endif
};
constexpr unsigned BoardPinCount = sizeof(BoardPins) / sizeof(BoardPins[0]);
static_assert(BoardPinCount == DIRECT_PWM_OUTPUT_CHANNELS, "Missing board PWM pin definitions");
Output outputs[BoardPinCount] {};
unsigned output_count{0};

/**
 * Identify the first output in a shared hardware submodule.
 *
 * @param i Index in the selected output group, not the board channel number.
 * @return True when no earlier output uses the same peripheral and submodule.
 */
bool leader(unsigned i)
{
	for (unsigned j = 0; j < i; ++j) {
		if (outputs[j].base() == outputs[i].base() && outputs[j].sm() == outputs[i].sm()) { return false; }
	}
	return true;
}

/**
 * Map a supported FlexPWM peripheral address to its clock gate.
 *
 * @return Clock-gate identifier, or -ENOTSUP for an unsupported peripheral.
 */
int clock_gate(uintptr_t base)
{
	switch (base) {
	case IMXRT_FLEXPWM1_BASE: return CCM_LPCG_PWM1;
	case IMXRT_FLEXPWM2_BASE: return CCM_LPCG_PWM2;
	default: return -ENOTSUP;
	}
}

/**
 * Validate and reserve the complete board-configured PWM group.
 *
 * Requires the caller's critical section. Check every mapping and channel
 * owner before configuring outputs. First acquisition also rejects active
 * submodules. Partial allocation failures release resources acquired by this
 * attempt; enabled peripheral clocks are left enabled. Later calls validate
 * retained ownership without recapturing the original state.
 *
 * @return 0 on success, -EBUSY for conflicts, or another negative errno value.
 */
int reserve()
{
	if (!owned) {
		output_count = 0;
		for (unsigned i = 0; i < MAX_TIMER_IO_CHANNELS; ++i) {
			if (io_timer_validate_channel_index(i) != 0) { continue; }
			if (i >= BoardPinCount) { return -EINVAL; }
			const auto &c = timer_io_channels[i];
			if (c.timer_index >= MAX_IO_TIMERS || c.sub_module >= SubmoduleCount ||
			    (c.val_offset != PWMA_VAL && c.val_offset != PWMB_VAL) ||
			    c.gpio_out != BoardPins[i].pwm || c.gpio_portpin != BoardPins[i].gpio) { return -EINVAL; }
			auto &o = outputs[output_count++];
			o.index = i;
			o.pwm_pin = BoardPins[i].pwm;
			o.low_pin = BoardPins[i].gpio;
			if (o.gpio_port() >= IMXRT_GPIO_NPORTS ||
			    IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(o.pwm_pin)) != IMXRT_PADCFG_PADBANK(IMXRT_PINSET_PADCFG(o.low_pin)) ||
			    IMXRT_PADCFG_PADIDX(IMXRT_PINSET_PADCFG(o.pwm_pin)) != IMXRT_PADCFG_PADIDX(IMXRT_PINSET_PADCFG(o.low_pin))) { return -EINVAL; }
			for (unsigned j = 0; j + 1 < output_count; ++j) {
				if (outputs[j].sm() == o.sm() && outputs[j].output_bit() == o.output_bit()) { return -EINVAL; }
			}
		}
		if (output_count != BoardPinCount) { return -EINVAL; }
	}

	// Validate the whole group before changing any output. Same-mode allocations
	// belonging to somebody else are conflicts too.
	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		if (io_timer_get_channel_mode(o.index) != (owned ? IOTimerChanMode_PWMOut : IOTimerChanMode_NotUsed)) { return -EBUSY; }
		if (clock_gate(o.base()) < 0) { return -ENOTSUP; }
	}
	if (owned) { return 0; }

	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		if (!leader(i)) { continue; }
		const int ret = imxrt_ccm_gate_on(clock_gate(o.base()), true);
		if (ret < 0) { return ret; }
		if ((getreg16(o.base() + IMXRT_FLEXPWM_MCTRL_OFFSET) & (MCTRL_RUN(o.bit()) | MCTRL_LDOK(o.bit()))) ||
		    (getreg16(o.base() + IMXRT_FLEXPWM_OUTEN_OFFSET) &
		     (OUTEN_PWMA_EN(o.bit()) | OUTEN_PWMB_EN(o.bit()) | OUTEN_PWMX_EN(o.bit())))) { return -EBUSY; }
	}

	bool timers[MAX_IO_TIMERS] {};
	unsigned allocated = 0;
	int ret = 0;
	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		const unsigned timer = o.channel().timer_index;
		if (!timers[timer]) {
			ret = io_timer_allocate_timer(timer, IOTimerChanMode_PWMOut);
			if (ret < 0) { break; }
			timers[timer] = true;
		}
		ret = io_timer_allocate_channel(o.index, IOTimerChanMode_PWMOut);
		if (ret < 0) { break; }
		++allocated;
	}
	if (ret < 0) {
		for (unsigned i = 0; i < allocated; ++i) { io_timer_unallocate_channel(outputs[i].index); }
		for (unsigned i = 0; i < MAX_IO_TIMERS; ++i) {
			if (timers[i]) { io_timer_unallocate_timer(i); }
		}
		return ret;
	}
	owned = true;
	return 0;
}

/**
 * Stop PWM generation and attempt to drive every owned test pin low.
 *
 * Continue across GPIO configuration failures so all outputs are attempted.
 * Requires group ownership and the caller's critical section.
 *
 * @return 0 on success, otherwise the first negative GPIO configuration error.
 */
int hold_low()
{
	int ret = 0;
	for (unsigned i = 0; i < output_count; ++i) {
		const int error = outputs[i].hold_low();
		if (ret == 0 && error < 0) { ret = error; }
	}
	running = false;
	return ret;
}

/**
 * Restore every pin and shared timer configuration from the original snapshot.
 *
 * First stop the group and drive it low. If that fails, skip restoration and
 * report the error. Keep the snapshot and allocations for later commands.
 * Counter phase, event history and status flags are not restored.
 *
 * @return 0 on success, otherwise the error from stopping the group.
 */
int restore()
{
	const int ret = hold_low();
	if (ret < 0) { return ret; }
	for (unsigned i = 0; i < output_count; ++i) {
		// Restore shared registers once and each output's enable/mask separately.
		outputs[i].restore_timer(leader(i));
	}
	for (unsigned i = 0; i < output_count; ++i) { outputs[i].restore_pin(); }
	return 0;
}

/**
 * Generate the same high time on every owned output at the configured rate.
 *
 * Requires a captured snapshot and the caller's critical section. Initialize
 * shared timers once when starting; positive-to-positive changes only update
 * buffered compares. Prepare every compare before committing reloads. Phase
 * alignment across submodules and peripherals is not guaranteed.
 *
 * @param pulse_us Positive pulse width in microseconds, already range-checked.
 * @return 0 on success, otherwise a negative errno value after attempting to
 *         stop the whole group and drive its pins low.
 */
int set_width(unsigned pulse_us)
{
	const bool starting = !running;
	if (starting) {
		const int ret = hold_low();
		if (ret < 0) { return ret; }
		for (unsigned i = 0; i < output_count; ++i) {
			if (leader(i)) { outputs[i].prepare_timer(); }
		}
	}
	// RM 67.5.10/67.5.12: A uses VAL2/VAL3, B uses VAL4/VAL5.
	const uint16_t ticks = (uint64_t(pulse_us) * CounterHz + 500000) / 1000000;
	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		if (leader(i)) { o.mctrl(MCTRL_LDOK(o.bit()), MCTRL_CLDOK(o.bit())); }
	}
	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		const uintptr_t compare = o.sm() + o.channel().val_offset;
		putreg16(ticks, compare);
		if (getreg16(compare) != ticks) { hold_low(); return -EIO; }
		modifyreg16(o.base() + IMXRT_FLEXPWM_MASK_OFFSET, o.mask_bit(), 0);
	}
	// All compares are prepared before any submodule is committed. Independent
	// peripherals do not promise phase-aligned edges or a simultaneous reload.
	for (unsigned i = 0; i < output_count; ++i) {
		auto &o = outputs[i];
		if (leader(i)) {
			o.mctrl(0, MCTRL_LDOK(o.bit()));
			if (starting) {
				modifyreg16(o.sm() + IMXRT_FLEXPWM_SM0CTRL_OFFSET, SMCTRL_LDMOD, 0);
				o.mctrl(0, MCTRL_RUN(o.bit()));
			}
		}
	}
	if (starting) {
		for (unsigned i = 0; i < output_count; ++i) {
			auto &o = outputs[i];
			modifyreg16(o.base() + IMXRT_FLEXPWM_OUTEN_OFFSET, 0, o.output_bit());
			const int ret = imxrt_config_gpio(o.pwm_pin);
			if (ret < 0) { hold_low(); return ret; }
		}
	}
	running = true;
	return 0;
}
}

/**
 * Report the selected group size for a successful command response.
 */
unsigned pwm_channel_count() { return output_count; }

/**
 * Reserve the group, capture its pre-test state once and apply the request.
 *
 * The caller holds exclusive PWM command ownership. Hardware operations run
 * inside an IRQ critical section; first-capture diagnostics print afterward.
 * No runtime parameter or EEPROM access is performed.
 *
 * @param pulse_us High time in microseconds; zero requests GPIO low.
 * @param restore_original Restore the original snapshot instead of setting width.
 * @return 0 on success, otherwise a negative errno value.
 */
int pwm_apply(unsigned pulse_us, bool restore_original)
{
	if (pulse_us > PwmMaxPulseUs) { return -EINVAL; }
	const irqstate_t flags = enter_critical_section();
	int ret = reserve();
	bool first = false;
	if (ret == 0) {
		first = !captured;
		if (first) {
			for (unsigned i = 0; i < output_count; ++i) { outputs[i].capture(leader(i)); }
			captured = true;
		}
		ret = restore_original ? restore() : pulse_us == 0 ? hold_low() : set_width(pulse_us);
	}
	leave_critical_section(flags);
	if (first) {
		for (unsigned i = 0; i < output_count; ++i) {
			const auto &o = outputs[i];
			const auto &s = o.saved;
			PX4_INFO_RAW("prodtest pwm: saved PWM%u mux=0x%08" PRIx32 ", pad=0x%08" PRIx32 "\n", o.index + 1, s.mux, s.pad);
			PX4_INFO_RAW("prodtest pwm: saved GPIO direction=%u, output=%u\n", unsigned(s.direction != 0), unsigned(s.output != 0));
			PX4_INFO_RAW("prodtest pwm: saved daisy=%" PRIu32 ",%" PRIu32 "\n", s.daisy[0], s.daisy[1]);
			if (!leader(i)) { continue; }
			PX4_INFO_RAW("prodtest pwm: saved timer mctrl=0x%04x, outen=0x%04x\n", s.mctrl, s.outen);
			PX4_INFO_RAW("prodtest pwm: saved mask=0x%04x, dtsrc=0x%04x\n", s.mask, s.dtsrcsel);
			for (unsigned j = 0; j < sizeof(SavedOffsets) / sizeof(SavedOffsets[0]); ++j) {
				PX4_INFO_RAW("prodtest pwm: saved SM register +0x%02x=0x%04x\n", SavedOffsets[j], s.registers[j]);
			}
		}
	}
	return ret;
}
}
