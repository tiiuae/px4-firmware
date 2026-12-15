/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stdint.h>

namespace prodtest
{
struct RtcReply {
	const char *status{"OK"};
	char text[192] {};
};

/**
 * Execute rtc get or rtc set <decimal Unix UTC seconds>, without printing.
 * @param argc Complete argument count, excluding protocol metadata.
 * @param argv Complete arguments beginning with prodtest rtc.
 * @param deadline Absolute monotonic time in microseconds, or zero for 100 ms.
 * @return Bounded result; set succeeds only after running-counter readback.
 * Requires the command layer's exclusive operation ownership. Invalid input
 * never accesses hardware. Sets persist in the battery domain; no system-clock
 * synchronization, boot initialization, calibration or alarm changes occur.
 */
RtcReply rtc_request(int argc, char *argv[], uint64_t deadline = 0);

/**
 * Read the BBNSM counter directly, retrying inconsistent split-register reads.
 * @param[out] seconds Whole counter seconds, interpreted as Unix UTC time.
 * @param[out] running True when RTC_EN is the enabled encoding.
 * @param deadline Absolute monotonic deadline in microseconds.
 * @return Zero, -ETIMEDOUT, or -EIO for an invalid enable encoding.
 * Requires exclusive BBNSM access; performs no writes and can read a stopped RTC.
 */
int rtc_get(uint32_t &seconds, bool &running, uint64_t deadline);

/**
 * Stop, program and start the BBNSM counter with zero fractional seconds.
 * @param seconds Unix UTC seconds, in the hardware's uint32 range.
 * @param deadline Absolute monotonic deadline in microseconds.
 * @return Zero, -ETIMEDOUT, or -EIO if control state/restoration is unconfirmed.
 * Requires exclusive BBNSM access. Preserves unrelated CTRL fields. Before any
 * counter write, failure attempts to restore the previous enable state; after
 * writing, always attempts to start the new time. Cleanup has its own 10 ms
 * budget and can exceed deadline. Failure can leave time changed or RTC stopped.
 * Does not touch the secure BBSM RTC or the OS clock; retains no RAM state.
 */
int rtc_set(uint32_t seconds, uint64_t deadline);
}
