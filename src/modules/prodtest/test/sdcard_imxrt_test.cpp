// Exercise the real read-only adapter using the checkout's RT1180 register definitions.
#include "../sdcard.hpp"
#include <assert.h>
#include <errno.h>
#include <arm_internal.h>
#include <hardware/imxrt_ccm.h>
#include <hardware/imxrt_usdhc.h>

static uint32_t protocol = 0x08800022, system_control = 0x008f020f;
static uint32_t root_hz = 198000000;
static int root_error;

uint32_t getreg32(uintptr_t address)
{
	assert(address == IMXRT_USDHC1_PROCTL || address == IMXRT_USDHC1_SYSCTL);
	return address == IMXRT_USDHC1_PROCTL ? protocol : system_control;
}

int imxrt_get_rootclock(uint32_t root, uint32_t *frequency)
{
	assert(root == CCM_CR_USDHC1);
	*frequency = root_hz;
	return root_error;
}

int main()
{
	prodtest::SdcardBusState state;
	assert(prodtest::sdcard_bus_state(state) == 0);
	assert(state.width == 4 && state.clock_hz == 49500000);
	system_control = 0x008f040f; // Captured normal-speed divider.
	assert(prodtest::sdcard_bus_state(state) == 0 && state.clock_hz == 24750000);
	protocol = 0;
	system_control = 0x10; // Prescaler bypass, divisor two.
	assert(prodtest::sdcard_bus_state(state) == 0 && state.width == 1 && state.clock_hz == 99000000);
	protocol = 4;
	system_control = 0x80ff; // Maximum prescaler and divisor.
	assert(prodtest::sdcard_bus_state(state) == 0 && state.width == 8 && state.clock_hz == 48339);
	protocol = 6; // Reserved width encoding must not look like four-bit mode.
	assert(prodtest::sdcard_bus_state(state) == 0 && state.width == 0);
	root_hz = 96000000;
	system_control = 0x100;
	assert(prodtest::sdcard_bus_state(state) == 0 && state.clock_hz == 48000000);
	root_error = -ENODEV;
	assert(prodtest::sdcard_bus_state(state) == -ENODEV && state.clock_hz == 0);
	root_error = 0;
	root_hz = 0;
	assert(prodtest::sdcard_bus_state(state) == -EIO && state.clock_hz == 0);
}
