/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once
#include <stdint.h>

namespace prodtest
{
struct CanReply {
	const char *status{"OK"};
	char text[320] {};
};

/**
 * Control the EVK CAN1/CAN3 echo worker with start or stop, without parameters.
 *
 * Fixed Classical CAN at 1 Mbit/s, standard IDs, request 0x600 and
 * port-specific responses 0x601/0x603 with identical length and payload.
 * Both ports are owned together; neither S pins nor CAN2 are controlled.
 * Runtime bitrate changes are unavailable. Invalid input leaves the running
 * session unchanged. Repeating start preserves the active worker and counters.
 * Echo survives shell disconnect until stop/reboot or an
 * I/O failure. OK start means both ports ready; OK stop means cleanup and task
 * exit confirmed. Controllers stay initialized and may ACK after stop; no new
 * echo is generated. Already queued transmissions may finish after stop.
 * Cleanup or hardware activation failures require reboot.
 *
 * @param argc Complete argument count after protocol metadata removal.
 * @param argv Command strings starting with prodtest can; not retained.
 * @param deadline Absolute hrt deadline in microseconds, or zero for a local
 *                 3-second control budget. Does not limit service lifetime.
 * @return Manual/protocol response; no host acceptance verdict is computed.
 */
CanReply can_request(int argc, char *argv[], uint64_t deadline = 0);
}
