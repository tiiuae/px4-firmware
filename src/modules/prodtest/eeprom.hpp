/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stdint.h>

namespace prodtest
{
struct EepromReply {
	const char *status{"OK"};
	char text[256] {};
};

/**
 * Test and restore the board's production-only EEPROM page.
 *
 * @param argc Complete argument count, excluding protocol metadata; must be two.
 * @param argv Complete arguments beginning with prodtest eeprom.
 * @param deadline Absolute hrt time in microseconds, or zero for a one-second budget.
 * @return OK only after changed data and restored original data both compare equal.
 *         Success text reports completed byte comparisons and zero mismatches
 *         separately for pattern readback and original-data restoration.
 *
 * Rejects overlapping EEPROM requests without queuing. Uses uncached MTD page
 * operations through the CRC-aware driver, never raw I2C or parameter addresses.
 * Once a write is attempted, restoration is attempted even after errors/deadline
 * expiry. Deadlines cannot preempt driver calls or bound restoration latency.
 * Power loss or forced task termination can prevent restoration; the reserved
 * page must contain no operational data. No result is printed until cleanup ends.
 * Other applications must not open the test partition or run whole-device erases.
 */
EepromReply eeprom_request(int argc, char *argv[], uint64_t deadline = 0);
}
