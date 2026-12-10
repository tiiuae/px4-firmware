// Actual EVK preparation with MMIO/clock/driver fixtures; no timing claims.
#include <can.h>
#include <arm_internal.h>
#include <imxrt_gpio.h>
#include <imxrt_clockconfig.h>
#include <imxrt_flexcan.h>
#include <arch/board/board.h>
#include <assert.h>
#include <errno.h>
#include <map>
#include <string>
#include <vector>

static std::map<uintptr_t, uint32_t> registers;
static std::vector<unsigned> registrations;
static std::vector<gpio_pinset_t> pins;
static std::string scenario;
static unsigned gates, delays;
extern "C" int __wrap_imxrt_config_gpio(gpio_pinset_t pinset);
extern "C" int imxrt_config_gpio(gpio_pinset_t pinset)
{
	pins.push_back(pinset);
	return 17; // Also check propagation of the real GPIO API return value.
}
extern "C" uint32_t getreg32(uintptr_t address) { return registers[address]; }
extern "C" void up_udelay(unsigned int microseconds) { assert(microseconds == 10); ++delays; }
extern "C" void putreg32(uint32_t value, uintptr_t address)
{
	for (uintptr_t base : {uintptr_t(IMXRT_CAN1_BASE), uintptr_t(IMXRT_CAN3_BASE)}) {
		const uintptr_t offset = address - base;
		if ((offset >= 0x80 && offset < 0xae0) || (offset >= 0xc20 && offset < 0x3200)) {
			assert(registers[base + IMXRT_CAN_CTRL2_OFFSET] & CAN_CTRL2_WRMFRZ);
			assert(registers[base + IMXRT_CAN_MCR_OFFSET] & CAN_MCR_FRZACK);
			assert(!(registers[base + 0xc0c] & (1u << 31)));
		}
		if (address == base + IMXRT_CAN_MCR_OFFSET) {
			if (value & CAN_MCR_MDIS) {
				if (scenario != "disable") { value |= CAN_MCR_LPMACK; }
			} else {
				value &= ~CAN_MCR_LPMACK;
				if (scenario != "freeze") { value |= CAN_MCR_FRZACK; }
			}
			if (scenario != "reset") { value &= ~CAN_MCR_SOFTRST; }
		}
	}
	registers[address] = value;
}
extern "C" void modifyreg32(uintptr_t address, uint32_t clearbits, uint32_t setbits)
{
	putreg32((getreg32(address) & ~clearbits) | setbits, address);
}
extern "C" int imxrt_ccm_gate_on(int gate, bool enabled)
{
	assert(enabled && gate == (gates == 0 ? CCM_LPCG_CAN1 : CCM_LPCG_CAN3));
	++gates;
	return scenario == "gate" ? -EIO : 0;
}
extern "C" int imxrt_caninitialize(int port)
{
	// This stands in for original driver registration, not a transfer engine.
	assert(gates == 2 && port == (registrations.empty() ? 1 : 3));
	for (uintptr_t base : {uintptr_t(IMXRT_CAN1_BASE), uintptr_t(IMXRT_CAN3_BASE)}) {
		for (unsigned offset = 0x80; offset < 0xae0; offset += 4) {
			assert(registers.count(base + offset) && registers[base + offset] == 0);
		}
		for (unsigned offset = 0xc20; offset < 0x3200; offset += 4) {
			assert(registers.count(base + offset) && registers[base + offset] == 0);
		}
		assert(!(registers[base + IMXRT_CAN_CTRL2_OFFSET] & CAN_CTRL2_WRMFRZ));
		assert(!(registers[base + IMXRT_CAN_CTRL1_OFFSET] & CAN_CTRL1_CLKSRC));
	}
	registrations.push_back(port);
	return scenario == "registration" ? -EAGAIN : 0;
}

int main(int argc, char **argv)
{
	assert(argc == 2);
	scenario = argv[1];
	// Every truncated CAN pin must recover all 64 bits, including peripheral
	// mode, pad drive and RX SION. Other descriptors must pass unchanged.
	for (gpio_pinset_t pin : {BOARD_CAN1_TX, BOARD_CAN1_RX, BOARD_CAN3_TX, BOARD_CAN3_RX}) {
		assert(__wrap_imxrt_config_gpio(uint32_t(pin)) == 17 && pins.back() == pin);
	}
	const gpio_pinset_t other = IOMUX_PIN(IOMUXC_PAD_GPIO_AON_08_LPUART1_TX, IOMUXC_PAD_DSE, 0);
	assert(__wrap_imxrt_config_gpio(other) == 17 && pins.back() == other);
	assert(__wrap_imxrt_config_gpio(BOARD_CAN1_RX) == 17 && pins.back() == BOARD_CAN1_RX);
	for (uintptr_t base : {uintptr_t(IMXRT_CAN1_BASE), uintptr_t(IMXRT_CAN3_BASE)}) {
		registers[base + IMXRT_CAN_CTRL1_OFFSET] = CAN_CTRL1_CLKSRC;
		registers[base + 0xc0c] = 1u << 31;
	}
	const int result = board_can_initialize();
	if (scenario == "gate") { assert(result == -EIO && registrations.empty()); }
	else if (scenario == "registration") { assert(result == -EAGAIN && registrations.size() == 1); }
	else if (scenario != "normal") { assert(result == -ETIMEDOUT && registrations.empty() && delays == 1000); }
	else {
		assert(result == 0 && registrations == std::vector<unsigned>({1, 3}));
		assert(board_can_check(2) == -EINVAL);
		assert(board_can_check(1) == -ETIMEDOUT); // Frozen until driver ifup.
		for (uintptr_t base : {uintptr_t(IMXRT_CAN1_BASE), uintptr_t(IMXRT_CAN3_BASE)}) {
			registers[base + IMXRT_CAN_MCR_OFFSET] = 0;
		}
		assert(board_can_check(1) == 0 && board_can_check(3) == 0);
		registers[IMXRT_CAN3_BASE + IMXRT_CAN_CTRL1_OFFSET] = CAN_CTRL1_CLKSRC;
		assert(board_can_check(3) == -EIO);
	}
}
