/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "eeprom.hpp"
#include "eeprom_platform.hpp"

#include <drivers/drv_hrt.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

namespace prodtest
{
namespace
{
pthread_mutex_t eeprom_mutex = PTHREAD_MUTEX_INITIALIZER;
constexpr uint64_t DefaultBudgetUs = 1000000;

/** Release test ownership on every return, including configuration failures. */
struct Guard {
	bool acquired{pthread_mutex_trylock(&eeprom_mutex) == 0};
	/** Release the EEPROM command mutex only if this guard acquired it. */
	~Guard() { if (acquired) { pthread_mutex_unlock(&eeprom_mutex); } }
};

/**
 * Format a bounded failure without printing or performing any EEPROM operation.
 *
 * @param status Static status string that outlives the returned reply.
 * @param stage Description of the failed stage, copied into the reply text.
 * @param error Driver/adapter error code, or zero when no such code is available.
 * @return Reply for the command layer to emit after required cleanup finishes.
 */
EepromReply failure(const char *status, const char *stage, int error)
{
	EepromReply reply;
	reply.status = status;
	snprintf(reply.text, sizeof(reply.text), "EEPROM: %s (%s, error=%d)", status, stage, error);
	return reply;
}

/**
 * Locate the first differing byte in two complete logical page buffers.
 *
 * @param expected Expected payload, containing at least size bytes.
 * @param actual Readback payload, containing at least size bytes.
 * @param size Validated logical payload length in bytes.
 * @return Zero-based byte offset of the first difference, or size
 *         when all payload bytes match. Physical CRC bytes are not compared here.
 */
unsigned mismatch(const uint8_t *expected, const uint8_t *actual, unsigned size)
{
	unsigned i = 0;

	while (i < size && expected[i] == actual[i]) { ++i; }

	return i;
}
}

/**
 * Execute backup, inverted-pattern verification and verified original restoration.
 *
 * @param argc Complete argument count without protocol metadata; must be two.
 * @param argv Complete command arguments beginning with prodtest eeprom.
 * @param deadline Absolute hrt deadline in microseconds, or zero for one second.
 * @return Bounded result; restoration failure takes precedence over test failure
 *         and timeout, and OK requires both comparisons within the checked budget.
 *
 * Rejects concurrent EEPROM requests without waiting. After an attempted pattern
 * write, restoration and readback run even on driver failure or deadline expiry.
 * The deadline cannot interrupt driver calls or bound cleanup duration. Original
 * contents exist only in RAM, so power loss or forced termination can prevent
 * restoration. The caller emits the result after this function releases ownership;
 * this function does not print, change parameters or control WP.
 */
EepromReply eeprom_request(int argc, char *argv[], uint64_t deadline)
{
	if (argc != 2 || strcmp(argv[1], "eeprom") != 0) {
		return failure("INVALID_COMMAND", "expected prodtest eeprom without operation arguments", 0);
	}

	Guard guard;

	if (!guard.acquired) { return failure("BUSY", "another EEPROM test is active", 0); }

	if (!deadline) { deadline = hrt_absolute_time() + DefaultBudgetUs; }

	EepromDevice device;
	int error = eeprom_prepare(device);

	if (error) { return failure("EEPROM_CONFIG_FAILED", "partition validation; no test write attempted", error); }

	if (!device.partition || !device.data_bytes || device.data_bytes > EepromMaxDataBytes) {
		return failure("EEPROM_CONFIG_FAILED", "invalid payload size; no test write attempted", 0);
	}

	const unsigned data_bytes = device.data_bytes;

	if (hrt_absolute_time() >= deadline) { return failure("EXEC_TIMEOUT", "before backup; no test write attempted", 0); }

	uint8_t original[EepromMaxDataBytes] {};
	uint8_t pattern[EepromMaxDataBytes] {};
	uint8_t actual[EepromMaxDataBytes] {};
	error = eeprom_read(device, original);

	if (error) { return failure("EEPROM_READ_FAILED", "backup; no test write attempted", error); }

	if (hrt_absolute_time() >= deadline) { return failure("EXEC_TIMEOUT", "before pattern write; no test write attempted", 0); }

	for (unsigned i = 0; i < data_bytes; ++i) { pattern[i] = static_cast<uint8_t>(~original[i]); }

	// An attempted write can change the page even when the driver reports failure.
	// Do not return or emit output until restoration has been attempted and read back.
	const char *status = "OK";
	const char *stage = "pattern write";
	error = eeprom_write(device, pattern);
	unsigned different = data_bytes;
	unsigned expected = 0;
	unsigned observed = 0;

	if (error) {
		status = "EEPROM_WRITE_FAILED";

	} else {
		stage = "pattern read";
		error = eeprom_read(device, actual);

		if (error) {
			status = "EEPROM_READ_FAILED";

		} else {
			different = mismatch(pattern, actual, data_bytes);

			if (different != data_bytes) {
				status = "EEPROM_VERIFY_FAILED";
				stage = "pattern compare";
				expected = pattern[different];
				observed = actual[different];
			}
		}
	}

	const int restore_write = eeprom_write(device, original);
	const int restore_read = eeprom_read(device, actual);
	const unsigned restore_difference = mismatch(original, actual, data_bytes);

	if (restore_write || restore_read || restore_difference != data_bytes) {
		EepromReply reply = failure("EEPROM_RESTORE_FAILED", "original page not confirmed restored",
					  restore_write ? restore_write : restore_read);
		snprintf(reply.text, sizeof(reply.text),
			 "EEPROM: EEPROM_RESTORE_FAILED (page=0x%04x write=%d read=%d mismatch=%u; test=%s). Page may be changed.",
			 device.physical_address, restore_write, restore_read, restore_difference, status);
		return reply;
	}

	if (strcmp(status, "OK") != 0) {
		EepromReply reply = failure(status, stage, error);

		if (different != data_bytes) {
			snprintf(reply.text, sizeof(reply.text),
				 "EEPROM: %s (page=0x%04x data_offset=%u expected=0x%02x actual=0x%02x); original restored",
				 status, device.physical_address, different, expected, observed);

		} else {
			snprintf(reply.text, sizeof(reply.text), "EEPROM: %s (%s, error=%d); original restored", status, stage, error);
		}

		return reply;
	}

	if (hrt_absolute_time() >= deadline) { return failure("EXEC_TIMEOUT", "test completed; original restored", 0); }

	EepromReply reply;
	// Each comparison reached the full payload length, establishing zero mismatches.
	snprintf(reply.text, sizeof(reply.text),
		 "EEPROM: OK page=0x%04x bytes=%u\n"
		 "pattern_readback: compared=%u mismatches=0\n"
		 "restore_readback: compared=%u mismatches=0",
		 device.physical_address, data_bytes, different, restore_difference);
	return reply;
}
}
