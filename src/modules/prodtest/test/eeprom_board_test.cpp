// Exercise the selected board manifest and shared adapter, using the real NuttX MTD ABI.
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/px4_manifest.h>
#include <nuttx/mtd/mtd.h>
#include <px4_platform_common/px4_mtd.h>
#include "../eeprom_platform.hpp"
#include "../eeprom_test_config.h"
#include "eeprom_layout.h"
#include <assert.h>
#include <errno.h>
#include <string.h>

using namespace prodtest;
#if defined(TEST_EEPROM_NATIVE)
static_assert(CONFIG_AT24XX_SIZE == TEST_EEPROM_NATIVE_KBIT, "Board EEPROM capacity mismatch");
static_assert(BOARD_EEPROM_PHYSICAL_PAGES == TEST_EEPROM_NATIVE_KBIT * 1024 / 8 / 32,
	      "Board physical page count mismatch");
#endif
static mtd_dev_s parent {}, parameters {}, test {}, extra {};
static mtd_dev_s *partitions[] = {&parameters, &test, nullptr};
static int counts[] = {BOARD_EEPROM_PHYSICAL_PAGES - 1, 1, 0};
static int types[] = {MTD_PARAMETERS, MTD_CALDATA, MTD_ID};
static const char *names[] = {"/fs/mtd_params", PRODTEST_EEPROM_TEST_PATH, nullptr};
static unsigned starts[] = {0, BOARD_EEPROM_PHYSICAL_PAGES - 1, 0};
static mtd_instance_s instance {&parent, counts, types, names, partitions, PX4_MK_I2C_DEVID(TEST_EEPROM_BUS, 0x50), 2};
static mtd_instance_s *instances[] = {&instance, nullptr};
static unsigned instance_count = 1;
static unsigned io_calls;
static int bad_geometry;
static bool fail_partinfo;
static ssize_t transfer_result = 1;

extern "C" mtd_instance_s **px4_mtd_get_instances(unsigned *count)
{
	*count = instance_count;
	return instances;
}

static unsigned index_of(mtd_dev_s *device)
{
	for (unsigned p = 0; p < instance.n_partitions_current; ++p) {
		if (partitions[p] == device) { return p; }
	}
	assert(false);
	return 0;
}

static int ioctl_fixture(mtd_dev_s *device, int command, unsigned long arg)
{
	if (command == BIOC_PARTINFO) {
		assert(device != &parent);
		const unsigned p = index_of(device);
		auto *info = reinterpret_cast<partition_info_s *>(arg);
		info->numsectors = counts[p];
		info->sectorsize = BOARD_EEPROM_DATA_BYTES;
		info->startsector = starts[p];
		return fail_partinfo ? -EIO : 0;
	}
	assert(command == MTDIOC_GEOMETRY);
	auto *geo = reinterpret_cast<mtd_geometry_s *>(arg);
	geo->blocksize = geo->erasesize = bad_geometry == 1 ? BOARD_EEPROM_DATA_BYTES + 1 : BOARD_EEPROM_DATA_BYTES;
	geo->neraseblocks = device == &parent ? BOARD_EEPROM_PHYSICAL_PAGES : counts[index_of(device)];
	if (bad_geometry == 2) { ++geo->neraseblocks; }
	return bad_geometry == 3 ? -EIO : 0;
}

static ssize_t read_fixture(mtd_dev_s *device, off_t start, size_t count, uint8_t *buffer)
{
	assert(device == &test && start == 0 && count == 1);
	++io_calls;
	memset(buffer, 0x55, BOARD_EEPROM_DATA_BYTES);
	return transfer_result;
}

static ssize_t write_fixture(mtd_dev_s *device, off_t start, size_t count, const uint8_t *buffer)
{
	assert(device == &test && start == 0 && count == 1 && buffer[0] == 0x55);
	++io_calls;
	return transfer_result;
}

int main()
{
	const px4_mft_s *manifest = board_get_manifest();
	assert(manifest->nmft == 1 && manifest->mfts[0]->type == MTD);
	const auto *mtd = static_cast<const px4_mtd_manifest_t *>(manifest->mfts[0]->pmft);
	assert(mtd->nconfigs == 1);
	const auto *entry = mtd->entries[0];
	assert(entry->device->bus_type == px4_mft_device_t::I2C);
	assert(entry->device->devid == PX4_MK_I2C_DEVID(TEST_EEPROM_BUS, 0x50));
	assert(entry->partd[0].type == MTD_PARAMETERS);
	assert(strcmp(entry->partd[0].path, "/fs/mtd_params") == 0);
#if defined(CONFIG_MODULES_PRODTEST)
	assert(entry->npart == 2);
	assert(entry->partd[0].nblocks == BOARD_EEPROM_PHYSICAL_PAGES - 1);
	assert(entry->partd[1].nblocks == 1);
	assert(strcmp(entry->partd[1].path, PRODTEST_EEPROM_TEST_PATH) == 0);
#else
	assert(entry->npart == 1);
	assert(entry->partd[0].nblocks == BOARD_EEPROM_PHYSICAL_PAGES);
#endif

	parent.ioctl = parameters.ioctl = test.ioctl = extra.ioctl = ioctl_fixture;
	test.bread = read_fixture;
	test.bwrite = write_fixture;
	EepromDevice device;
	assert(eeprom_prepare(device) == 0);
	assert(device.partition == &test && device.data_bytes == BOARD_EEPROM_DATA_BYTES);
	assert(device.physical_address == (BOARD_EEPROM_PHYSICAL_PAGES - 1) * BOARD_EEPROM_PHYSICAL_PAGE_BYTES);
	uint8_t buffer[EepromMaxDataBytes] {};
	assert(eeprom_read(device, buffer) == 0 && buffer[BOARD_EEPROM_DATA_BYTES - 1] == 0x55);
	assert(eeprom_write(device, buffer) == 0);
	transfer_result = 0;
	assert(eeprom_read(device, buffer) == -EIO && eeprom_write(device, buffer) == -EIO);
	transfer_result = -ETIMEDOUT;
	assert(eeprom_read(device, buffer) == -ETIMEDOUT && eeprom_write(device, buffer) == -ETIMEDOUT);
	const unsigned before = io_calls;
	for (int failure = 1; failure <= 3; ++failure) {
		bad_geometry = failure;
		assert(eeprom_prepare(device) < 0 && device.partition == nullptr);
	}
	bad_geometry = 0;
	fail_partinfo = true;
	assert(eeprom_prepare(device) < 0 && !device.partition);
	fail_partinfo = false;
	instance.n_partitions_current = 1;
	assert(eeprom_prepare(device) < 0);
	instance.n_partitions_current = 2;
	counts[0]++;
	assert(eeprom_prepare(device) < 0);
	counts[0]--;
	names[1] = "/fs/mtd_params";
	assert(eeprom_prepare(device) < 0);
	names[1] = PRODTEST_EEPROM_TEST_PATH;
	instance.devid = PX4_MK_I2C_DEVID(TEST_EEPROM_BUS == 2 ? 3 : 2, 0x52);
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	instance.devid = PX4_MK_I2C_DEVID(TEST_EEPROM_BUS, 0x50);

	// Paths/types, partition ordering and count are independent of test execution.
	names[0] = "/fs/renamed_parameters";
	types[1] = MTD_ID;
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	instance.n_partitions_current = 3;
	partitions[0] = &extra; names[0] = "/fs/other"; types[0] = MTD_MFT_REV; counts[0] = 4; starts[0] = 0;
	partitions[1] = &test; names[1] = PRODTEST_EEPROM_TEST_PATH; types[1] = MTD_ID; counts[1] = 1; starts[1] = 4;
	partitions[2] = &parameters; names[2] = "/fs/renamed_parameters"; types[2] = MTD_PARAMETERS;
	counts[2] = BOARD_EEPROM_PHYSICAL_PAGES - 5; starts[2] = 5;
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	assert(device.physical_address == 4 * BOARD_EEPROM_PHYSICAL_PAGE_BYTES);
	starts[1] = 3; // Incorrect physical offset overlaps the preceding partition.
	assert(eeprom_prepare(device) == -EINVAL && !device.partition);
	starts[1] = 4;
	starts[2] = 4; // Parameter storage must not overlap the test area either.
	assert(eeprom_prepare(device) == -EINVAL && !device.partition);
	starts[2] = 5;
	types[1] = MTD_PARAMETERS;
	assert(eeprom_prepare(device) == -EINVAL);
	types[1] = MTD_ID;
	types[2] = MTD_ID; // No parameter partitions are needed for a safe test region.
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	types[2] = MTD_PARAMETERS;
	types[0] = MTD_PARAMETERS; // Multiple parameter partitions are also allowed.
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	types[0] = MTD_MFT_REV;
	names[0] = PRODTEST_EEPROM_TEST_PATH; // Duplicate name within the same device.
	assert(eeprom_prepare(device) == -EINVAL && !device.partition);
	names[0] = "/fs/other";

	mtd_instance_s unrelated = instance;
	const char *unrelated_names[] = {"/fs/unrelated"};
	unrelated.partition_names = unrelated_names;
	unrelated.n_partitions_current = 1;
	instances[0] = &unrelated;
	instances[1] = &instance;
	instance_count = 2;
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	instances[0] = nullptr;
	assert(eeprom_prepare(device) == 0 && device.partition == &test);
	instances[0] = &instance;
	mtd_instance_s duplicate = instance;
	duplicate.devid = PX4_MK_I2C_DEVID(1, 0x54);
	instances[1] = &duplicate;
	assert(eeprom_prepare(device) == -EINVAL && device.partition == nullptr);
	instance_count = 0;
	assert(eeprom_prepare(device) == -ENODEV);
	assert(io_calls == before); // Configuration rejection must never touch data.
}
