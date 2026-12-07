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
#include <hardware/imxrt_ccm.h>
#include "../pwm.hpp"

const uintptr_t g_gpio_base[IMXRT_GPIO_NPORTS] = {
	IMXRT_GPIO1_BASE, IMXRT_GPIO2_BASE, IMXRT_GPIO3_BASE,
	IMXRT_GPIO4_BASE, IMXRT_GPIO5_BASE, IMXRT_GPIO6_BASE
};
const io_timers_t io_timers[] = {
	{IMXRT_FLEXPWM1_BASE}, {IMXRT_FLEXPWM1_BASE},
#if TEST_PWM_CHANNELS == 12
	{IMXRT_FLEXPWM1_BASE}, {IMXRT_FLEXPWM2_BASE}, {IMXRT_FLEXPWM2_BASE}, {IMXRT_FLEXPWM2_BASE}
#endif
};
const timer_io_channels_t timer_io_channels[MAX_TIMER_IO_CHANNELS] = {
#define CHANNEL(n, timer, sub, val) {GPIO_FMU_PWM##n, GPIO_FMU_PWM##n##_GPIO, timer, val, sub}
	CHANNEL(1, 0, 0, PWMA_VAL), CHANNEL(2, 0, 0, PWMB_VAL),
	CHANNEL(3, 1, 1, PWMA_VAL), CHANNEL(4, 1, 1, PWMB_VAL),
#if TEST_PWM_CHANNELS == 12
	CHANNEL(5, 2, 2, PWMB_VAL), CHANNEL(6, 2, 2, PWMA_VAL),
	CHANNEL(7, 3, 0, PWMA_VAL), CHANNEL(8, 3, 0, PWMB_VAL),
	CHANNEL(9, 4, 1, PWMA_VAL), CHANNEL(10, 4, 1, PWMB_VAL),
	CHANNEL(11, 5, 2, PWMB_VAL), CHANNEL(12, 5, 2, PWMA_VAL),
#endif
#undef CHANNEL
};
static std::map<uintptr_t, uint32_t> registers, initial;
static std::vector<uintptr_t> writes;
static int modes[MAX_TIMER_IO_CHANNELS] {};
static bool timer_owned[MAX_IO_TIMERS] {};
static unsigned irq_depth, compare_calls, gate_calls;
static int clock_error, fail_gate = -1, fail_timer = -1, fail_channel = -1;
static int fail_compare = -1, fail_mux = -1, fail_low = -1;
static std::string log_output;
static constexpr unsigned Count = TEST_PWM_CHANNELS;
static constexpr unsigned SmStride = IMXRT_FLEXPWM_SM1CNT_OFFSET - IMXRT_FLEXPWM_SM0CNT_OFFSET;
static uintptr_t base(unsigned i) { return io_timers[timer_io_channels[i].timer_index].base; }
static uintptr_t sm(unsigned i) { return base(i) + timer_io_channels[i].sub_module * SmStride; }
static unsigned sm_bit(unsigned i) { return 1u << timer_io_channels[i].sub_module; }
static uintptr_t mux(unsigned i) { return IMXRT_IOMUXC_WKUP_BASE + 0x10 + IMXRT_PADCFG_PADIDX(IMXRT_PINSET_PADCFG(timer_io_channels[i].gpio_out)) * 4; }
static uintptr_t pad(unsigned i) { return mux(i) + 0x248; }
static unsigned gpio_bit(unsigned i) { return 1u << ((IMXRT_PINSET_GPIO(timer_io_channels[i].gpio_portpin) & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT); }
static uintptr_t daisy(unsigned i)
{
	const auto cfg = IMXRT_PINSET_PADCFG(timer_io_channels[i].gpio_out);
	return IMXRT_PADCFG_DSYIDX(cfg) == IMXRT_PADCFG_NO_DSYIDX ? 0 :
	       (IMXRT_PADCFG_DSYBANK(cfg) == IMXRT_PADCFG_BANK_AON ? IMXRT_IOMUXC_AON_BASE + 0xe8 : IMXRT_IOMUXC_WKUP_BASE + 0x4a0) + IMXRT_PADCFG_DSYIDX(cfg) * 4;
}
static unsigned enable(unsigned i) { return timer_io_channels[i].val_offset == PWMA_VAL ? OUTEN_PWMA_EN(sm_bit(i)) : OUTEN_PWMB_EN(sm_bit(i)); }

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
	for (unsigned i = 0; i < Count; ++i) {
		if (address == sm(i) + timer_io_channels[i].val_offset) {
			++compare_calls;
			if (int(i) == fail_compare) { return; }
		}
	}
	for (const uintptr_t b : {IMXRT_FLEXPWM1_BASE, IMXRT_FLEXPWM2_BASE}) {
		if (address != b + IMXRT_FLEXPWM_MCTRL_OFFSET) { continue; }
		value &= ~((value & MCTRL_CLDOK_MASK) >> MCTRL_CLDOK_SHIFT);
		value &= ~MCTRL_CLDOK_MASK;
		for (unsigned sub = 0; sub < 4; ++sub) {
			if (getreg16(b + sub * SmStride + IMXRT_FLEXPWM_SM0CTRL_OFFSET) & SMCTRL_LDMOD) {
				value &= ~MCTRL_LDOK(1u << sub);
			}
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
int imxrt_ccm_gate_on(int gate, bool enabled)
{
	assert(enabled && (gate == CCM_LPCG_PWM1 || gate == CCM_LPCG_PWM2));
	++gate_calls;
	return gate == fail_gate ? -EIO : clock_error;
}
int io_timer_validate_channel_index(unsigned channel) { return channel < Count ? 0 : -EINVAL; }
int io_timer_get_channel_mode(unsigned channel) { return modes[channel]; }
int io_timer_allocate_timer(unsigned timer, io_timer_channel_mode_t mode)
{
	assert(timer < Count / 2 && mode == IOTimerChanMode_PWMOut && !timer_owned[timer]);
	if (int(timer) == fail_timer) { return -EBUSY; }
	timer_owned[timer] = true;
	return 0;
}
int io_timer_allocate_channel(unsigned channel, io_timer_channel_mode_t mode)
{
	assert(channel < Count && modes[channel] == IOTimerChanMode_NotUsed);
	if (int(channel) == fail_channel) { return -EBUSY; }
	modes[channel] = mode;
	return 0;
}
int io_timer_unallocate_timer(unsigned timer) { assert(timer_owned[timer]); timer_owned[timer] = false; return 0; }
int io_timer_unallocate_channel(unsigned channel) { assert(modes[channel] == IOTimerChanMode_PWMOut); modes[channel] = IOTimerChanMode_NotUsed; return IOTimerChanMode_PWMOut; }
void imxrt_gpio_write(gpio_pinset_t pin, bool value)
{
	for (unsigned i = 0; i < Count; ++i) {
		if (pin == timer_io_channels[i].gpio_portpin) {
			modifyreg32(IMXRT_GPIO_PDOR(GPIO4), gpio_bit(i), value ? gpio_bit(i) : 0);
			return;
		}
	}
	assert(false);
}
int imxrt_config_gpio(gpio_pinset_t pin)
{
	for (unsigned i = 0; i < Count; ++i) {
		const auto &c = timer_io_channels[i];
		if (pin != c.gpio_out && pin != c.gpio_portpin) { continue; }
		if (pin == c.gpio_out) {
			assert((getreg32(mux(i)) & 0xf) == 5);
			assert(getreg16(sm(i) + IMXRT_FLEXPWM_SM0VAL1_OFFSET) == 2577);
			assert(getreg16(sm(i) + IMXRT_FLEXPWM_SM0VAL2_OFFSET) == 0);
			assert(getreg16(sm(i) + IMXRT_FLEXPWM_SM0VAL4_OFFSET) == 0);
			assert(getreg16(sm(i) + c.val_offset) > 0);
			assert(!(getreg16(sm(i) + IMXRT_FLEXPWM_SM0CTRL_OFFSET) & SMCTRL_LDMOD));
			assert(!(getreg16(base(i) + IMXRT_FLEXPWM_MCTRL_OFFSET) & MCTRL_LDOK(sm_bit(i))));
			assert(getreg16(base(i) + IMXRT_FLEXPWM_MCTRL_OFFSET) & MCTRL_RUN(sm_bit(i)));
			assert(getreg16(base(i) + IMXRT_FLEXPWM_OUTEN_OFFSET) & enable(i));
			if (int(i) == fail_mux) { return -EIO; }
		} else {
			assert(!(getreg32(IMXRT_GPIO_PDOR(GPIO4)) & gpio_bit(i)));
			if (int(i) == fail_low) { return -EIO; }
		}
		putreg32(IMXRT_PADCFG_MUX(IMXRT_PINSET_PADCFG(pin)), mux(i));
		putreg32(IMXRT_PINSET_PADCTL(pin), pad(i));
		if (pin == c.gpio_out && daisy(i)) { putreg32(IMXRT_PADCFG_DSY(IMXRT_PINSET_PADCFG(pin)), daisy(i)); }
		return 0;
	}
	assert(false);
	return -EINVAL;
}
static void check_low()
{
	for (unsigned i = 0; i < Count; ++i) {
		assert((getreg32(mux(i)) & 0xf) == 5);
		assert(getreg32(IMXRT_GPIO_PDDR(GPIO4)) & gpio_bit(i));
		assert(!(getreg32(IMXRT_GPIO_PDOR(GPIO4)) & gpio_bit(i)));
		assert(!(getreg16(base(i) + IMXRT_FLEXPWM_MCTRL_OFFSET) & MCTRL_RUN(sm_bit(i))));
		assert(!(getreg16(base(i) + IMXRT_FLEXPWM_OUTEN_OFFSET) & enable(i)));
	}
}
static void check_neighbors()
{
	unsigned pin_mask = 0;
	for (unsigned i = 0; i < Count; ++i) { pin_mask |= gpio_bit(i); }
	for (const uintptr_t reg : {IMXRT_GPIO_PDDR(GPIO4), IMXRT_GPIO_PDOR(GPIO4)}) {
		assert((getreg32(reg) & ~pin_mask) == (initial.at(reg) & ~pin_mask));
	}
	const uintptr_t b = IMXRT_FLEXPWM1_BASE;
	assert(getreg16(b + IMXRT_FLEXPWM_MCTRL_OFFSET) & MCTRL_RUN(8));
	assert(getreg16(b + IMXRT_FLEXPWM_OUTEN_OFFSET) & OUTEN_PWMA_EN(8));
	assert(getreg16(b + 3 * SmStride + IMXRT_FLEXPWM_SM0VAL1_OFFSET) == 1234);
	assert((getreg16(b + IMXRT_FLEXPWM_DTSRCSEL_OFFSET) & 0xf000) == 0x3000);
#if TEST_PWM_CHANNELS == 4
	// No writes to the second FlexPWM peripheral on EVK.
	for (const auto address : writes) { assert(address < IMXRT_FLEXPWM2_BASE || address >= IMXRT_FLEXPWM2_BASE + 0x1000); }
#endif
}
static void check_restored()
{
	for (const auto &entry : initial) { assert(getreg32(entry.first) == entry.second); }
}
static void check_unallocated()
{
	for (unsigned i = 0; i < Count; ++i) { assert(modes[i] == IOTimerChanMode_NotUsed); }
	for (bool allocated : timer_owned) { assert(!allocated); }
	assert(writes.empty() && log_output.empty());
}
int main(int argc, char **argv)
{
	for (unsigned i = 0; i < Count; ++i) {
		registers[mux(i)] = 0x15;
		registers[pad(i)] = 6 + i;
		if (daisy(i)) { registers[daisy(i)] = 7; }
		for (unsigned offset : {IMXRT_FLEXPWM_SM0INIT_OFFSET, IMXRT_FLEXPWM_SM0CTRL2_OFFSET,
			IMXRT_FLEXPWM_SM0CTRL_OFFSET, IMXRT_FLEXPWM_SM0VAL1_OFFSET,
			IMXRT_FLEXPWM_SM0VAL2_OFFSET, IMXRT_FLEXPWM_SM0VAL3_OFFSET,
			IMXRT_FLEXPWM_SM0VAL4_OFFSET, IMXRT_FLEXPWM_SM0VAL5_OFFSET,
			IMXRT_FLEXPWM_SM0FRACVAL2_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL3_OFFSET,
			IMXRT_FLEXPWM_SM0FRACVAL4_OFFSET, IMXRT_FLEXPWM_SM0FRACVAL5_OFFSET,
			IMXRT_FLEXPWM_SM0FRCTRL_OFFSET, IMXRT_FLEXPWM_SM0OCTRL_OFFSET,
			IMXRT_FLEXPWM_SM0DISMAP0_OFFSET, IMXRT_FLEXPWM_SM0DISMAP1_OFFSET}) {
			registers[sm(i) + offset] = offset + 8;
		}
		registers[base(i) + IMXRT_FLEXPWM_MCTRL_OFFSET] = MCTRL_RUN(8) | MCTRL_IPOL(7);
		registers[base(i) + IMXRT_FLEXPWM_OUTEN_OFFSET] = OUTEN_PWMA_EN(8);
		registers[base(i) + IMXRT_FLEXPWM_MASK_OFFSET] = MASK_MASKA(15) | MASK_MASKB(15);
		registers[base(i) + IMXRT_FLEXPWM_DTSRCSEL_OFFSET] = 0x321f;
		registers[base(i) + 3 * SmStride + IMXRT_FLEXPWM_SM0VAL1_OFFSET] = 1234;
	}
	registers[IMXRT_GPIO_PDDR(GPIO4)] = 0x55555555;
	registers[IMXRT_GPIO_PDOR(GPIO4)] = 0xaaaaaaaa;
	initial = registers;
	assert(prodtest::pwm_apply(2001, false) == -EINVAL && writes.empty());
	modes[Count - 1] = IOTimerChanMode_PWMOut;
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	modes[Count - 1] = IOTimerChanMode_NotUsed;
	clock_error = -EIO;
	assert(prodtest::pwm_apply(1500, false) == -EIO);
	clock_error = 0;
#if TEST_PWM_CHANNELS == 12
	fail_gate = CCM_LPCG_PWM2;
	assert(prodtest::pwm_apply(1500, false) == -EIO);
	check_unallocated();
	fail_gate = -1;
#endif
	for (unsigned i = 0; i < Count / 2; ++i) {
		fail_timer = i;
		assert(prodtest::pwm_apply(1500, false) == -EBUSY);
		check_unallocated();
	}
	fail_timer = -1;
	for (unsigned i = 0; i < Count; ++i) {
		fail_channel = i;
		assert(prodtest::pwm_apply(1500, false) == -EBUSY);
		check_unallocated();
	}
	fail_channel = -1;
	registers[base(Count - 1) + IMXRT_FLEXPWM_MCTRL_OFFSET] |= MCTRL_RUN(sm_bit(Count - 1));
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	registers[base(Count - 1) + IMXRT_FLEXPWM_MCTRL_OFFSET] &= ~MCTRL_RUN(sm_bit(Count - 1));

	registers[base(Count - 1) + IMXRT_FLEXPWM_OUTEN_OFFSET] |= OUTEN_PWMB_EN(sm_bit(Count - 1));
	assert(prodtest::pwm_apply(1500, false) == -EBUSY && writes.empty());
	registers[base(Count - 1) + IMXRT_FLEXPWM_OUTEN_OFFSET] &= ~OUTEN_PWMB_EN(sm_bit(Count - 1));

	const std::string first = argc > 1 ? argv[1] : "pulse";
	assert(prodtest::pwm_apply(first == "zero" ? 0 : 1500, first == "off") == 0);
	assert(prodtest::pwm_channel_count() == Count);
	for (unsigned i = 0; i < Count; ++i) {
		assert(log_output.find("saved PWM" + std::to_string(i + 1) + " mux=") != std::string::npos);
	}
	if (first == "zero") { check_low(); }
	if (first == "off") { check_restored(); }
	const auto snapshot_log = log_output;
	const unsigned gates_after_start = gate_calls;
	for (unsigned cycle = 0; cycle < 30; ++cycle) {
		for (const auto &request : std::map<unsigned, unsigned>{{1, 1}, {1000, 1031}, {1500, 1547}, {2000, 2063}}) {
			assert(prodtest::pwm_apply(request.first, false) == 0);
			check_neighbors();
			for (unsigned i = 0; i < Count; ++i) {
				assert(getreg16(sm(i) + timer_io_channels[i].val_offset) == request.second);
			}
		}
		assert(prodtest::pwm_apply(0, false) == 0);
		check_low();
		assert(prodtest::pwm_apply(0, true) == 0);
		check_restored();
		assert(log_output == snapshot_log && gate_calls == gates_after_start);
	}
	fail_compare = Count - 1;
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	check_low();
	fail_compare = -1;
	fail_mux = Count - 1;
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	check_low();
	fail_mux = -1;
	fail_low = Count - 1;
	assert(prodtest::pwm_apply(0, false) == -EIO);
	assert(prodtest::pwm_apply(1000, false) == -EIO);
	fail_low = -1;
	assert(prodtest::pwm_apply(1000, false) == 0);
	assert(prodtest::pwm_apply(0, true) == 0);
	check_restored();
	assert(compare_calls > 120 * Count && irq_depth == 0);
	puts("PWM group: A/B compares, capture once, zero, restore, rollback and failures passed");
}
