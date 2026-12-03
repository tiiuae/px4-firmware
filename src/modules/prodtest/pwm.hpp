/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

namespace prodtest
{
constexpr unsigned PwmMaxPulseUs = 2000;

struct PwmReply {
	const char *status{"OK"};
	char text[112] {};
};
// Shared by the manual CLI and framed requests. Does not print the reply.
PwmReply pwm_request(int argc, char *argv[]);
// argv contains the complete prodtest command line.
int pwm_command(int argc, char *argv[]);
// Board-specific implementation. Called with exclusive command ownership.
int pwm_apply(unsigned pulse_us, bool restore);
}
