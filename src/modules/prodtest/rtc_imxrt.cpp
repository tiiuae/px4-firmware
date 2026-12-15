/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "rtc.hpp"

#include <nuttx/config.h>
#include <arm_internal.h>
#include <drivers/drv_hrt.h>
#include <errno.h>

#if !defined(CONFIG_ARCH_CHIP_MIMXRT1189CVM8C)
#error "prodtest RTC supports the RT1189 BBNSM only"
#endif

namespace prodtest
{
namespace
{
// IMXRT1180RM Rev. 10, 25.6.1: BBNSM non-secure map; not the older SNVS block.
constexpr uintptr_t Control = 0x44440008;
constexpr uintptr_t CounterLow = 0x44440040;
constexpr uintptr_t CounterHigh = 0x44440044;
constexpr uint32_t EnableMask = 3;
constexpr uint32_t Stopped = 1;
constexpr uint32_t Running = 2;
constexpr uint64_t CleanupUs = 10000;

/**
 * Change only RTC_EN and poll its synchronized readback until deadline.
 * @param state Valid two-bit enable encoding: 01 stopped, 10 running.
 * @param deadline Absolute monotonic time in microseconds.
 * @return Zero when the encoding is observed, otherwise -ETIMEDOUT.
 * Requires exclusive BBNSM ownership. Writes CTRL before checking the polling
 * deadline; timeout leaves the requested transition unconfirmed, without rollback.
 */
int enable(uint32_t state, uint64_t deadline)
{
	putreg32((getreg32(Control) & ~EnableMask) | state, Control);

	while (hrt_absolute_time() < deadline) {
		if ((getreg32(Control) & EnableMask) == state) { return 0; }
	}

	return -ETIMEDOUT;
}
}

/**
 * Read whole seconds from the 47-bit BBNSM counter without changing hardware.
 *
 * @param[out] seconds Unix UTC seconds, assigned only after two consecutive
 *                     combined reads agree; the 15 fractional bits are discarded.
 * @param[out] running Enable state sampled before counter reads; may be assigned
 *                     even if subsequent counter sampling times out.
 * @param deadline Absolute HRT deadline in microseconds.
 * @return Zero on a consistent sample, -ETIMEDOUT on budget expiry, or -EIO
 *         for an invalid RTC_EN encoding.
 *
 * Requires exclusive BBNSM ownership across both control and counter reads.
 * Repeat reads because low-register rollover between separate high/low accesses
 * can combine old high bits with new low bits. A stopped counter remains stopped;
 * no persistent RAM state is retained.
 */
int rtc_get(uint32_t &seconds, bool &running, uint64_t deadline)
{
	if (hrt_absolute_time() >= deadline) { return -ETIMEDOUT; }

	const uint32_t state = getreg32(Control) & EnableMask;

	if (state != Stopped && state != Running) { return -EIO; }

	running = state == Running;
	uint32_t previous = 0;
	bool sampled = false;

	while (hrt_absolute_time() < deadline) {
		const uint32_t high = getreg32(CounterHigh);
		const uint32_t low = getreg32(CounterLow);
		const uint32_t current = ((high & 0x7fffU) << 17) | (low >> 15);

		if (sampled && current == previous) {
			seconds = current;
			return 0;
		}

		previous = current;
		sampled = true;
	}

	return -ETIMEDOUT;
}

/**
 * Program BBNSM whole seconds while stopped, then start the counter.
 *
 * @param seconds Unix UTC seconds, encoded as uint32 seconds plus zero fraction.
 * @param deadline Absolute HRT deadline in microseconds.
 * @return Zero after confirmed restart within budget, -ETIMEDOUT for operation
 *         budget expiry, or -EIO for invalid/unconfirmed enable or recovery state.
 *
 * Requires exclusive BBNSM ownership; does not disable interrupts while polling.
 * Preserves all CTRL fields except RTC_EN and writes no alarm/calibration/GPR
 * registers. Before counter programming, a stop failure or timeout attempts to
 * restore the original enable encoding. After programming, restart is attempted
 * even if the operation deadline has expired. Each recovery/restart attempt gets
 * a separate 10 ms budget; failure may leave new time installed or RTC stopped.
 * Does not restore the old counter, change OS time, or retain shared RAM state.
 */
int rtc_set(uint32_t seconds, uint64_t deadline)
{
	if (hrt_absolute_time() >= deadline) { return -ETIMEDOUT; }

	const uint32_t original = getreg32(Control) & EnableMask;

	if (original != Stopped && original != Running) { return -EIO; }

	int error = enable(Stopped, deadline);

	if (error || hrt_absolute_time() >= deadline) {
		// Restore ownership state even if the stop acknowledgement arrived late.
		return enable(original, hrt_absolute_time() + CleanupUs) ? -EIO : -ETIMEDOUT;
	}

	putreg32(seconds >> 17, CounterHigh);
	putreg32(seconds << 15, CounterLow);
	// Restart even after budget expiry: leaving the clock stopped loses time.
	error = enable(Running, hrt_absolute_time() + CleanupUs);

	if (error) { return -EIO; }

	return hrt_absolute_time() >= deadline ? -ETIMEDOUT : 0;
}
}
