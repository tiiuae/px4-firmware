/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "rtc.hpp"

#include <drivers/drv_hrt.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

namespace prodtest
{
/**
 * Validate a manual/framed RTC operation and format its hardware result.
 *
 * @param argc Complete argument count after protocol metadata is removed.
 * @param argv Arguments beginning with prodtest rtc; set accepts decimal uint32
 *             Unix UTC seconds and get accepts no additional arguments.
 * @param deadline Absolute HRT deadline in microseconds; zero selects 100 ms.
 * @return OK with epoch/running state, INVALID_COMMAND without hardware access,
 *         EXEC_TIMEOUT on budget expiry, or RTC_FAILED on hardware/readback error.
 *
 * The caller holds exclusive production-operation ownership and prints the
 * reply. A set must read back a running counter within elapsed monotonic time
 * plus one second of quantization allowance. No OS-clock APIs are called.
 * Failed sets may have changed/stopped the RTC; hardware cleanup can exceed
 * the operation deadline and does not roll back the previous counter value.
 */
RtcReply rtc_request(int argc, char *argv[], uint64_t deadline)
{
	RtcReply reply;
	const bool set = argc == 4 && strcmp(argv[2], "set") == 0;
	const bool get = argc == 3 && strcmp(argv[2], "get") == 0;
	uint32_t requested = 0;
	bool valid = (set || get) && strcmp(argv[1], "rtc") == 0;

	if (set) {
		valid = valid && argv[3][0] != '\0';

		for (const char *p = argv[3]; valid && *p; ++p) {
			const unsigned digit = static_cast<unsigned>(*p - '0');

			if (digit > 9 || requested > (UINT32_MAX - digit) / 10) {
				valid = false;
			} else {
				requested = requested * 10 + digit;
			}
		}
	}

	if (!valid) {
		reply.status = "INVALID_COMMAND";
		snprintf(reply.text, sizeof(reply.text),
			 "RTC: expected prodtest rtc get or prodtest rtc set <decimal Unix UTC seconds 0..4294967295>");
		return reply;
	}

	const uint64_t started = hrt_absolute_time();

	if (!deadline) { deadline = started + 100000; }

	int error = set ? rtc_set(requested, deadline) : 0;
	uint32_t seconds = 0;
	bool running = false;

	if (!error) { error = rtc_get(seconds, running, deadline); }

	const uint64_t finished = hrt_absolute_time();

	if (!error && finished >= deadline) { error = -ETIMEDOUT; }
	if (!error && set && (!running || uint32_t(seconds - requested) > (finished - started) / 1000000 + 1)) {
		error = -EIO;
	}

	if (error) {
		reply.status = error == -ETIMEDOUT ? "EXEC_TIMEOUT" : "RTC_FAILED";
		snprintf(reply.text, sizeof(reply.text), "RTC: %s error=%d%s", reply.status, error,
			 set ? "; time may have changed or stopped; check prodtest rtc get" : "");
	} else {
		snprintf(reply.text, sizeof(reply.text), "RTC BBNSM: epoch_seconds=%" PRIu32 " running=%u",
			 seconds, unsigned(running));
	}

	return reply;
}
}
