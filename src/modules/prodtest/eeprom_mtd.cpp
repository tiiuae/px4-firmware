/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/px4_manifest.h>
#include <nuttx/mtd/mtd.h>
#include <px4_platform_common/px4_mtd.h>
#include <errno.h>
#include <string.h>

#include "eeprom_layout.h"
#include "eeprom_platform.hpp"
#include "eeprom_test_config.h"

namespace prodtest
{
static_assert(PRODTEST_EEPROM_TEST_PAGES == 1, "EEPROM assembly test requires one logical block");
static_assert(BOARD_EEPROM_DATA_BYTES > 0 && BOARD_EEPROM_DATA_BYTES <= EepromMaxDataBytes,
	      "EEPROM payload exceeds test stack-buffer limit");

/**
 * Validate logical geometry without reading EEPROM contents or invoking recovery.
 *
 * @param device Parent or partition MTD device; nullptr is rejected.
 * @param pages Expected number of logical blocks, each corresponding to a physical
 *              page with the board-configured payload and CRC overhead.
 * @return True when the driver's geometry matches the expected sizes/count.
 *
 * This checks configuration, not actual physical capacity. No data I/O occurs.
 */
static bool geometry(mtd_dev_s *device, unsigned pages)
{
	mtd_geometry_s value {};
	return device && MTD_IOCTL(device, MTDIOC_GEOMETRY, reinterpret_cast<unsigned long>(&value)) == 0
	       && value.blocksize == BOARD_EEPROM_DATA_BYTES && value.erasesize == BOARD_EEPROM_DATA_BYTES
	       && value.neraseblocks == pages;
}

/**
 * Validate all partitions and obtain the test region's actual physical offset.
 *
 * @param instance Initialized parent and partition descriptors from the manifest.
 * @param test_index Index of the uniquely named test partition in this instance.
 * @param region Receives the borrowed test region only on success.
 * @return Zero for a consistent, nonoverlapping layout, otherwise -EINVAL.
 *
 * Parameter storage is identified by its MTD_PARAMETERS role, independently of
 * path or index. All partition counts, logical geometries and BIOC_PARTINFO
 * offsets must agree with the sequential layout created by px4_mtd_config().
 * The test partition may appear anywhere and carry any non-parameter metadata
 * type. One one-block test area is required; the number of parameter or other
 * partitions is unrestricted. No data is read, written or allocated.
 */
static int validate_region(const mtd_instance_s &instance, unsigned test_index, EepromDevice &region)
{
	if (!instance.partition_block_counts || !instance.partition_types || !instance.part_dev
	    || !geometry(instance.mtd_dev, BOARD_EEPROM_PHYSICAL_PAGES)) {
		return -EINVAL;
	}

	unsigned offset = 0;
	unsigned test_offset = 0;

	for (unsigned p = 0; p < instance.n_partitions_current; ++p) {
		const int blocks = instance.partition_block_counts[p];

		if (!instance.partition_names[p] || blocks <= 0
		    || static_cast<unsigned>(blocks) > BOARD_EEPROM_PHYSICAL_PAGES - offset
		    || !geometry(instance.part_dev[p], blocks)) {
			return -EINVAL;
		}

		partition_info_s info {};

		if (MTD_IOCTL(instance.part_dev[p], BIOC_PARTINFO, reinterpret_cast<unsigned long>(&info)) != 0
		    || info.startsector < 0 || static_cast<unsigned long>(info.startsector) != offset
		    || info.numsectors != static_cast<unsigned>(blocks) || info.sectorsize != BOARD_EEPROM_DATA_BYTES) {
			return -EINVAL;
		}

		if (p == test_index) {
			if (blocks != PRODTEST_EEPROM_TEST_PAGES || instance.partition_types[p] == MTD_PARAMETERS) { return -EINVAL; }

			test_offset = offset;
		}

		offset += blocks;
	}

	region.partition = instance.part_dev[test_index];
	region.physical_address = test_offset * BOARD_EEPROM_PHYSICAL_PAGE_BYTES;
	region.data_bytes = BOARD_EEPROM_DATA_BYTES;
	return 0;
}

/**
 * Locate the named test partition and validate separation from other storage.
 *
 * @param device Receives a borrowed MTD partition, physical byte offset and
 *               payload byte count; cleared on entry and every failure.
 * @return Zero on success, -ENODEV if no test partition exists, or -EINVAL for
 *         duplicate names, inconsistent geometry/offsets or an invalid layout.
 *
 * Requires completed board initialization and immutable storage configuration.
 * Bus/address come from the board manifest. Partition names identify the test
 * area, while roles identify parameters; neither indices nor parameter paths
 * are assumed. No EEPROM data access, allocation or parameter change occurs.
 * Other clients must not access the test area or erase its parent during testing.
 * Existing driver transfers use stack-local buffers and I2C serialization. Both
 * boards currently leave WP unchanged; GPIO WP control would need a concurrency
 * review before it could be used alongside concurrent parameter saves.
 */
int eeprom_prepare(EepromDevice &device)
{
	device = {};
	unsigned count = 0;
	mtd_instance_s **instances = px4_mtd_get_instances(&count);

	if (!instances) { return -ENODEV; }

	EepromDevice selected;

	for (unsigned i = 0; i < count; ++i) {
		const mtd_instance_s *instance = instances[i];

		if (!instance || !instance->partition_names) { continue; }

		for (unsigned p = 0; p < instance->n_partitions_current; ++p) {
			if (!instance->partition_names[p] || strcmp(instance->partition_names[p], PRODTEST_EEPROM_TEST_PATH) != 0) { continue; }

			if (selected.partition || validate_region(*instance, p, selected) != 0) { return -EINVAL; }
		}
	}

	if (!selected.partition) { return -ENODEV; }

	device = selected;
	return 0;
}

/**
 * Read one logical test block directly through the CRC-aware MTD driver.
 *
 * @param device Validated region from eeprom_prepare(); requires exclusive test
 *               ownership throughout the backup/write/read/restore sequence.
 * @param data Buffer of at least device.data_bytes bytes; valid only on success.
 * @return Zero for exactly one block read, -ENODEV for a null partition, a driver
 *         error, or -EIO for an incomplete block count.
 *
 * Block zero is relative to the test partition. Direct access bypasses FTL/BCH
 * caches. The driver validates/removes CRC bytes; its existing retries and CRC
 * recovery still apply, so a failed read may rewrite the page and must not pass.
 */
int eeprom_read(const EepromDevice &device, uint8_t *data)
{
	auto *partition = static_cast<mtd_dev_s *>(device.partition);

	if (!partition) { return -ENODEV; }

	const ssize_t result = MTD_BREAD(partition, 0, PRODTEST_EEPROM_TEST_PAGES, data);
	return result == PRODTEST_EEPROM_TEST_PAGES ? 0 : (result < 0 ? static_cast<int>(result) : -EIO);
}

/**
 * Program one logical test block, letting the existing driver generate its CRC.
 *
 * @param device Validated region from eeprom_prepare(); requires exclusive test
 *               ownership and a saved original payload for later restoration.
 * @param data At least device.data_bytes payload bytes to program.
 * @return Zero for exactly one block accepted, -ENODEV for a null partition, a
 *         driver error, or -EIO for an incomplete block count.
 *
 * Bypasses FTL/BCH caches. Failure may still have changed data; success does not
 * prove programming completion or actual contents. After any attempted pattern
 * write the caller must restore and verify the original through uncached reads.
 * This adapter changes neither WP nor parameter settings.
 */
int eeprom_write(const EepromDevice &device, const uint8_t *data)
{
	auto *partition = static_cast<mtd_dev_s *>(device.partition);

	if (!partition) { return -ENODEV; }

	const ssize_t result = MTD_BWRITE(partition, 0, PRODTEST_EEPROM_TEST_PAGES, data);
	return result == PRODTEST_EEPROM_TEST_PAGES ? 0 : (result < 0 ? static_cast<int>(result) : -EIO);
}
}
