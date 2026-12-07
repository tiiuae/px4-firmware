/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */

#include "pwm.hpp"
#include "pwm_defaults.hpp"

#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/log.h>

namespace prodtest
{
namespace
{
// Flat-image tasks share this guard and the hardware adapter's saved state.
px4::atomic<unsigned> active {0};
}

/**
 * Validate the pulse width/off argument, acquire PWM ownership and format the result.
 */
PwmReply pwm_request(int argc, char *argv[])
{
	PwmReply reply;
	unsigned pulse_us = 0;
	const bool restore = argc == 3 && strcmp(argv[2], "off") == 0;
	bool valid = argc == 3 && argv[2][0] != '\0';

	if (valid && !restore) {
		for (const char *p = argv[2]; *p; ++p) {
			if (*p < '0' || *p > '9') {
				valid = false;
				break;
			}

			const unsigned digit = unsigned(*p - '0');

			// Check the next digit before multiplication to prevent overflow.
			if (pulse_us > PwmMaxPulseUs / 10 ||
			    (pulse_us == PwmMaxPulseUs / 10 && digit > PwmMaxPulseUs % 10)) {
				valid = false;
				break;
			}

			pulse_us = pulse_us * 10 + digit;
		}
	}

	if (!valid) {
		reply.status = "INVALID_COMMAND";
		snprintf(reply.text, sizeof(reply.text), "usage: prodtest pwm <0..%u|off>", PwmMaxPulseUs);
		return reply;
	}

	if (active.fetch_or(1) != 0) {
		reply.status = "BUSY";
		snprintf(reply.text, sizeof(reply.text), "BUSY");
		return reply;
	}

	const int ret = pwm_apply(pulse_us, restore);

	if (ret < 0) {
		reply.status = ret == -EBUSY ? "BUSY" : "OPERATION_FAILED";
		snprintf(reply.text, sizeof(reply.text), "FAILED (%d)", ret);

	} else if (restore) {
		snprintf(reply.text, sizeof(reply.text), "%u PWM outputs restored to pre-test configuration", pwm_channel_count());

	} else {
		snprintf(reply.text, sizeof(reply.text), "%u PWM outputs=%u us, frequency=%u Hz%s", pwm_channel_count(), pulse_us,
			 PwmDefaultRateHz, pulse_us == 0 ? " (GPIO low)" : "");
	}

	active.store(0);
	return reply;
}

/**
 * Print the shared PWM request result and convert its status to a shell exit code.
 */
int pwm_command(int argc, char *argv[])
{
	const auto reply = pwm_request(argc, argv);
	PX4_INFO_RAW("prodtest pwm: %s\n", reply.text);
	return strcmp(reply.status, "OK") == 0 ? 0 : 1;
}
}
