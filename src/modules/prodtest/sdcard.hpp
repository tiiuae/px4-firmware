/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stdint.h>

namespace prodtest
{
struct SdcardReply {
	const char *status{"OK"};
	char text[384] {};
};

/** Host-controller settings sampled while the test owns the mounted card. */
struct SdcardBusState {
	unsigned width{0};
	unsigned clock_hz{0};
};

/**
 * Read the current boards' USDHC1 bus width and nominal SD clock without writes.
 * @param[out] state Decoded width in bits and clock in Hz; zero means unavailable.
 * @return Zero on success, or a negative errno if the root clock cannot be read.
 * Requires exclusive card access after mounting; does not initialize the card.
 * Frequency is derived from the active root/dividers, not electrically measured.
 */
int sdcard_bus_state(SdcardBusState &state);

/**
 * Mount /dev/mmcsd0, verify two file patterns and remove the test file.
 *
 * @param argc Complete argument count without protocol metadata; must be two.
 * @param argv Complete arguments beginning with prodtest sdcard.
 * @param deadline Absolute hrt time in microseconds, or zero for a ten-second budget.
 * @return OK only with a four-bit, 49.5 MHz bus, both comparisons, successful
 * cleanup and a final deadline check.
 *
 * Requires exclusive SD ownership: no other application may mount/use the card
 * during this call. Refuses an existing mount at /fs/microsd and never formats
 * media. The fixture card must negotiate four-bit operation at nominally 49.5 MHz;
 * bus checks run before file writes. /fs/microsd/prodtest_sdcard.tmp is reserved
 * scratch space: existing contents are discarded on open. After a successful write open,
 * cleanup closes descriptors, removes only that file and unmounts only its own
 * mount, even on failure/timeout. The first error is retained; secondary flush,
 * close and cleanup errno values remain in the report.
 * A missing device is reported as an undetected card; physical absence and
 * initialization failure cannot be distinguished from the device node alone.
 * Driver calls cannot be preempted by the deadline. Power loss/termination may
 * leave the test file; the next run replaces it. No reboot, raw-sector
 * write or retention test.
 */
SdcardReply sdcard_request(int argc, char *argv[], uint64_t deadline = 0);
}
