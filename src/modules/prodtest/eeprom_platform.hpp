/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stdint.h>

namespace prodtest
{
// Stack-buffer limit, not a device geometry. Larger logical pages are rejected.
constexpr unsigned EepromMaxDataBytes = 128;

/** Validated board-owned test region; contains exactly one logical MTD block. */
struct EepromDevice {
	void *partition{nullptr};
	unsigned physical_address{0};
	unsigned data_bytes{0};
};

/**
 * Find the production-only test partition and validate its board-owned layout.
 *
 * @param device Receives a borrowed MTD partition, physical byte address and
 *               logical payload size in bytes. Left empty on failure.
 * @return Zero on success, otherwise a negative errno; performs no EEPROM writes.
 *
 * Requires completed board storage initialization. The board owns the partition
 * for the entire boot; there is no allocation or release. Must reject absent,
 * overlapping, unexpected-capacity or unexpected-geometry configurations.
 */
int eeprom_prepare(EepromDevice &device);

/**
 * Read the complete logical test page, bypassing FTL/BCH caches.
 *
 * @param device Validated device from eeprom_prepare().
 * @param data Buffer of at least device.data_bytes bytes; receives the payload.
 *             The driver validates the physical CRC.
 * @return Zero on an exact one-page read, otherwise a negative errno.
 *
 * Existing driver CRC-recovery behavior still applies: an invalid page can be
 * rewritten by the driver, but the read fails and the test must not report OK.
 */
int eeprom_read(const EepromDevice &device, uint8_t *data);

/**
 * Write one logical test page, allowing the existing driver to generate its CRC.
 *
 * @param device Validated device from eeprom_prepare().
 * @param data At least device.data_bytes payload bytes to program.
 * @return Zero on an exact one-page write, otherwise a negative errno.
 *
 * Even failure may have modified EEPROM. A subsequent uncached read must confirm
 * programming completion and actual contents; I2C acknowledgement is insufficient.
 */
int eeprom_write(const EepromDevice &device, const uint8_t *data);
}
