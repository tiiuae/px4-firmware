/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

namespace prodtest
{
constexpr unsigned PwmMaxPulseUs = 2000;

struct PwmReply {
	const char *status{"OK"};
	char text[112] {};
};
/**
 * Validate and execute a PWM request shared by manual and framed commands.
 *
 * Rejects overlapping PWM requests without queuing. Invalid arguments leave
 * hardware unchanged. Does not print the reply; the first hardware operation
 * may print the saved pre-test configuration.
 *
 * @param argc Number of arguments in the complete prodtest command line.
 * @param argv Arguments including the program name, pwm and width/off value.
 * @return Status and bounded result text for the caller to format.
 */
PwmReply pwm_request(int argc, char *argv[]);
/**
 * Execute a manual PWM command and print its result.
 *
 * @param argc Number of arguments in the complete prodtest command line.
 * @param argv Complete command arguments without framing metadata.
 * @return 0 on success, otherwise 1.
 */
int pwm_command(int argc, char *argv[]);
/**
 * Return the number of outputs selected by the hardware adapter.
 *
 * Read under exclusive PWM command ownership after a successful pwm_apply().
 * The count is zero before the first hardware request.
 */
unsigned pwm_channel_count();
/**
 * Apply one setting to all board-configured PWM outputs.
 *
 * Requires exclusive PWM command ownership. Captures the original configuration
 * once in shared RAM. Output settings and resource reservations persist after
 * return; off restores configuration but retains reservations until reboot.
 *
 * @param pulse_us Requested high time in microseconds, at most PwmMaxPulseUs.
 *                 Zero drives all test pins low when restore is false.
 * @param restore Restore the saved pre-test configuration instead of generating
 *                pulses. pulse_us is still range-checked.
 * @return 0 on success, otherwise a negative errno value. Failures after pulse
 *         programming starts attempt to stop the group and drive its pins low.
 */
int pwm_apply(unsigned pulse_us, bool restore);
}
