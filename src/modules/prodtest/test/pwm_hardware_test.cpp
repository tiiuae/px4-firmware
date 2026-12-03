// Real adapter with register, clock and low-level API fixtures. No timing claims.
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <map>
#include <string>
#include <vector>
#include <board_config.h>
#include <px4_arch/io_timer.h>
#include <nuttx/irq.h>
#include <arm_internal.h>
#include "../pwm.hpp"

const uintptr_t g_gpio_base[IMXRT_GPIO_NPORTS] = {
	IMXRT_GPIO1_BASE, IMXRT_GPIO2_BASE, IMXRT_GPIO3_BASE,
	IMXRT_GPIO4_BASE, IMXRT_GPIO5_BASE, IMXRT_GPIO6_BASE
};
const io_timers_t io_timers[] = {{IMXRT_FLEXPWM1_BASE}, {IMXRT_FLEXPWM1_BASE}};
const timer_io_channels_t timer_io_channels[MAX_TIMER_IO_CHANNELS] = {
	{GPIO_FMU_PWM1, GPIO_FMU_PWM1_GPIO, 0, IMXRT_FLEXPWM_SM0VAL3_OFFSET, 0},
	{0, 0, 0, IMXRT_FLEXPWM_SM0VAL5_OFFSET, 0},
	{0, 0, 1, IMXRT_FLEXPWM_SM0VAL3_OFFSET, 1},
};
static std::map<uintptr_t, uint32_t> registers;
static std::map<uintptr_t, uint32_t> initial;
static std::vector<uintptr_t> writes;
static int modes[MAX_TIMER_IO_CHANNELS] {};
static unsigned irq_depth;
static int clock_error, timer_error, channel_error, compare_error, mux_error, low_mux_error;
static unsigned compare_calls, timer_calls;
static std::string log_output;
static constexpr uintptr_t Base = IMXRT_FLEXPWM1_BASE;
static constexpr uintptr_t Mux = IMXRT_IOMUXC_WKUP_BASE + 0x10 + 63 * 4;
static constexpr uintptr_t Pad = Mux + 0x248;
static constexpr uintptr_t Daisy = IMXRT_IOMUXC_WKUP_BASE + 0x4a0 + 21 * 4;
static constexpr unsigned Run = MCTRL_RUN(1);
static constexpr unsigned Enable = OUTEN_PWMA_EN(1);

irqstate_t enter_critical_section() { return irq_depth++; }
void leave_critical_section(irqstate_t flags) { assert(irq_depth == flags + 1); --irq_depth; }
uint16_t getreg16(uintptr_t address) { return registers[address]; }
uint32_t getreg32(uintptr_t address) { return registers[address]; }
void putreg32(uint32_t value, uintptr_t address)
{
	assert(irq_depth > 0);
	writes.push_back(address);
	registers[address] = value;
}
void putreg16(uint16_t value, uintptr_t address)
{
	if (address == Base + IMXRT_FLEXPWM_SM0VAL3_OFFSET) {
		++compare_calls;
		if (compare_error) { return; }
	}

	// CLDOK is a write-one command, not stored; emulate LDOK cancellation.
	if (address == Base + IMXRT_FLEXPWM_MCTRL_OFFSET) {
		value &= ~((value & MCTRL_CLDOK_MASK) >> MCTRL_CLDOK_SHIFT);
		value &= ~MCTRL_CLDOK_MASK;
		// With immediate load, LDOK self-clears without a running counter.
		if (getreg16(Base + IMXRT_FLEXPWM_SM0CTRL_OFFSET) & SMCTRL_LDMOD) {
			value &= ~MCTRL_LDOK(1);
		}
	}
	putreg32(value, address);
}
void modifyreg16(uintptr_t address, uint16_t clear, uint16_t set) { putreg16((getreg16(address) & ~clear) | set, address); }
void modifyreg32(uintptr_t address, uint32_t clear, uint32_t set) { putreg32((getreg32(address) & ~clear) | set, address); }
int test_printf(const char *format, ...)
{
	assert(irq_depth == 0);
	char buffer[128];
	va_list args;
	va_start(args, format);
	int n = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);
	assert(n >= 0 && unsigned(n) < sizeof(buffer));
	log_output += buffer;
	return n;
}
int imxrt_ccm_gate_on(int, bool enabled) { assert(enabled); return clock_error; }
int io_timer_validate_channel_index(unsigned channel) { return channel < 3 ? 0 : -EINVAL; }
int io_timer_get_channel_mode(unsigned channel) { return modes[channel]; }
int io_timer_allocate_timer(unsigned timer, io_timer_channel_mode_t mode)
{
	assert(timer == 0 && mode == IOTimerChanMode_PWMOut);
	++timer_calls;
	return timer_error;
}
int io_timer_allocate_channel(unsigned channel, io_timer_channel_mode_t mode)
{
	assert(channel == 0);
	if (channel_error) { return channel_error; }
	modes[channel] = mode;
	return 0;
}
int io_timer_unallocate_timer(unsigned timer) { assert(timer == 0); --timer_calls; return 0; }
void imxrt_gpio_write(gpio_pinset_t pin, bool value)
{
	assert(pin == GPIO_FMU_PWM1_GPIO);
	modifyreg32(IMXRT_GPIO_PDOR(GPIO4), 1, value ? 1 : 0);
}
int imxrt_config_gpio(gpio_pinset_t pin)
{
	if (pin == GPIO_FMU_PWM1) {
		// First request must be programmed while the pin is still GPIO low.
		assert((getreg32(Mux) & 0xf) == 5);
		assert(getreg16(Base + IMXRT_FLEXPWM_SM0VAL1_OFFSET) == 2577);
		assert(getreg16(Base + IMXRT_FLEXPWM_SM0VAL2_OFFSET) == 0);
		assert(getreg16(Base + IMXRT_FLEXPWM_SM0VAL3_OFFSET) > 0);
		assert(!(getreg16(Base + IMXRT_FLEXPWM_SM0CTRL_OFFSET) & SMCTRL_LDMOD));
		assert(!(getreg16(Base + IMXRT_FLEXPWM_MCTRL_OFFSET) & MCTRL_LDOK(1)));
		assert((getreg16(Base + IMXRT_FLEXPWM_MCTRL_OFFSET) & Run) &&
		       (getreg16(Base + IMXRT_FLEXPWM_OUTEN_OFFSET) & Enable));
		if (mux_error) { return mux_error; }
	} else {
		assert(pin == GPIO_FMU_PWM1_GPIO);
		assert(!(getreg32(IMXRT_GPIO_PDOR(GPIO4)) & 1));
		if (low_mux_error) { return low_mux_error; }
	}
	putreg32(IMXRT_PADCFG_MUX(IMXRT_PINSET_PADCFG(pin)), Mux);
	putreg32(IMXRT_PINSET_PADCTL(pin), Pad);
	if (pin == GPIO_FMU_PWM1) { putreg32(2, Daisy); }
	return 0;
}

static void check_low()
{
	assert((getreg32(Mux) & 0xf) == 5);
	assert((getreg32(IMXRT_GPIO_PDDR(GPIO4)) & 1) != 0);
	assert((getreg32(IMXRT_GPIO_PDOR(GPIO4)) & 1) == 0);
	assert((getreg16(Base + IMXRT_FLEXPWM_MCTRL_OFFSET) & Run) == 0);
	assert((getreg16(Base + IMXRT_FLEXPWM_OUTEN_OFFSET) & Enable) == 0);
}

int main(int argc, char **argv)
{
	// Distinct values catch replacing the original snapshot with a later test state.
	registers[Mux] = 0x15;
	registers[Pad] = 6;
	registers[Daisy] = 3;
	registers[IMXRT_GPIO_PDDR(GPIO4)] = 0x40;
	registers[IMXRT_GPIO_PDOR(GPIO4)] = 0x81;
	for (unsigned offset : {IMXRT_FLEXPWM_SM0INIT_OFFSET, IMXRT_FLEXPWM_SM0CTRL2_OFFSET,
		     IMXRT_FLEXPWM_SM0CTRL_OFFSET, IMXRT_FLEXPWM_SM0VAL1_OFFSET,
		     IMXRT_FLEXPWM_SM0VAL2_OFFSET, IMXRT_FLEXPWM_SM0VAL3_OFFSET,
		     IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET,
		     IMXRT_FLEXPWM_SM0FRCTRL_OFFSET, IMXRT_FLEXPWM_SM0OCTRL_OFFSET,
		     IMXRT_FLEXPWM_SM0DISMAP0_OFFSET, IMXRT_FLEXPWM_SM0DISMAP1_OFFSET}) {
		registers[Base + offset] = offset + 8;
	}
	registers[Base + IMXRT_FLEXPWM_MCTRL_OFFSET] = MCTRL_RUN(2) | MCTRL_IPOL(1);
	registers[Base + IMXRT_FLEXPWM_OUTEN_OFFSET] = OUTEN_PWMA_EN(2);
	registers[Base + IMXRT_FLEXPWM_MASK_OFFSET] = MASK_MASKA(3);
	registers[Base + IMXRT_FLEXPWM_DTSRCSEL_OFFSET] = 0x321f;
	registers[Base + IMXRT_FLEXPWM_SM0VAL5_OFFSET] = 777; // Neighbor PWM_B
	registers[Base + IMXRT_FLEXPWM_SM1VAL1_OFFSET] = 1234; // Another submodule
	initial = registers;
	assert(prodtest::pwm_apply(2001, false) == -EINVAL && writes.empty());
	modes[1] = IOTimerChanMode_PWMOut;
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	modes[1] = IOTimerChanMode_NotUsed;
	clock_error = -EIO;
	assert(prodtest::pwm_apply(1500, false) == -EIO && writes.empty());
	clock_error = 0;
	timer_error = -EBUSY;
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	timer_error = 0;
	channel_error = -EBUSY;
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	channel_error = 0;
	registers[Base + IMXRT_FLEXPWM_MCTRL_OFFSET] |= Run;
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	registers[Base + IMXRT_FLEXPWM_MCTRL_OFFSET] &= ~Run;

	const std::string first = argc > 1 ? argv[1] : "pulse";
	assert(prodtest::pwm_apply(first == "zero" ? 0 : 1500, first == "off") == 0);
	assert(log_output.find("saved PWM1 mux=0x00000015, pad=0x00000006") != std::string::npos);
	if (first == "zero") { check_low(); }
	const auto snapshot_log = log_output;
	for (unsigned cycle = 0; cycle < 30; ++cycle) {
		for (const auto &request : std::map<unsigned, unsigned>{{1, 1}, {1000, 1031}, {1500, 1547}, {2000, 2063}}) {
			assert(prodtest::pwm_apply(request.first, false) == 0);
			assert(getreg16(Base + IMXRT_FLEXPWM_SM0VAL3_OFFSET) == request.second);
		}
		assert(prodtest::pwm_apply(0, false) == 0);
		check_low();
		assert(prodtest::pwm_apply(0, true) == 0);
		for (const auto &entry : initial) { assert(getreg32(entry.first) == entry.second); }
		assert(log_output == snapshot_log);
	}
	compare_error = -EIO;
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	check_low();
	compare_error = 0;
	mux_error = -EIO;
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	check_low();
	mux_error = 0;
	low_mux_error = -EIO;
	assert(prodtest::pwm_apply(0, false) == -EIO);
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	low_mux_error = 0;
	assert(prodtest::pwm_apply(1000, false) == 0);
	assert(prodtest::pwm_apply(0, true) == 0);
	for (const auto &entry : initial) { assert(getreg32(entry.first) == entry.second); }
	assert(compare_calls > 120 && irq_depth == 0);
	puts("PWM adapter: capture once, zero, restore, ownership, ordering, failures and neighbors passed");
}
