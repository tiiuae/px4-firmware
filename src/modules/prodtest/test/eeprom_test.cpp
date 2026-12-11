// Run the actual EEPROM test engine against a page-level fault-injection fixture.
#include "../eeprom.hpp"
#include "../eeprom_platform.hpp"
#include <drivers/drv_hrt.h>
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

using namespace prodtest;
static uint8_t page[EepromMaxDataBytes], initial[EepromMaxDataBytes];
static unsigned data_bytes = 30;
static unsigned reads, writes;
static unsigned fail_read, fail_write, corrupt_read;
static bool protected_page, partial_write, overlap, expire_after_write;
static uint64_t now;
static int prepare_error;

uint64_t hrt_absolute_time() { return now; }
int prodtest::eeprom_prepare(EepromDevice &device)
{
	device.physical_address = 0x1fe0;
	device.partition = page;
	device.data_bytes = data_bytes;
	return prepare_error;
}
int prodtest::eeprom_read(const EepromDevice &, uint8_t *data)
{
	++reads;
	if (reads == fail_read) { return -EIO; }
	memcpy(data, page, data_bytes);
	if (reads == corrupt_read) { data[3] ^= 0x80; }
	return 0;
}
int prodtest::eeprom_write(const EepromDevice &, const uint8_t *data)
{
	++writes;
	if (overlap) {
		overlap = false;
		char app[] = "prodtest", command[] = "eeprom";
		char *args[] = {app, command, nullptr};
		assert(strcmp(eeprom_request(2, args).status, "BUSY") == 0);
	}
	if (expire_after_write) { now += 2000000; }
	if (!protected_page) { memcpy(page, data, partial_write && writes == fail_write ? 7 : data_bytes); }
	return writes == fail_write ? -EIO : 0;
}

static void reset()
{
	reads = writes = fail_read = fail_write = corrupt_read = 0;
	protected_page = partial_write = overlap = expire_after_write = false;
	prepare_error = 0;
	data_bytes = 30;
	now = 100;
	for (unsigned i = 0; i < sizeof(page); ++i) { page[i] = initial[i] = i * 7; }
}

static EepromReply run(const char *expected)
{
	char app[] = "prodtest", command[] = "eeprom";
	char *args[] = {app, command, nullptr};
	const auto reply = eeprom_request(2, args);
	if (strcmp(reply.status, expected)) { fprintf(stderr, "%s != %s: %s\n", reply.status, expected, reply.text); }
	assert(strcmp(reply.status, expected) == 0);
	if (strcmp(expected, "OK") == 0) {
		char text[sizeof(reply.text)] {};
		snprintf(text, sizeof(text),
			 "EEPROM: OK page=0x1fe0 bytes=%u\n"
			 "pattern_readback: compared=%u mismatches=0\n"
			 "restore_readback: compared=%u mismatches=0", data_bytes, data_bytes, data_bytes);
		assert(strcmp(reply.text, text) == 0);
	} else {
		assert(strstr(reply.text, "EEPROM: OK") == nullptr);
		assert(strstr(reply.text, "pattern_readback:") == nullptr);
		assert(strstr(reply.text, "restore_readback:") == nullptr);
	}
	return reply;
}

int main()
{
	reset();
	for (unsigned i = 0; i < 50; ++i) {
		run("OK");
		assert(memcmp(page, initial, sizeof(page)) == 0);
	}
	assert(reads == 150 && writes == 100);

	const unsigned sizes[] = {1, 30, 62, EepromMaxDataBytes};
	for (unsigned size : sizes) {
		reset(); data_bytes = size;
		run("OK");
		assert(memcmp(page, initial, sizeof(page)) == 0);
		assert(reads == 3 && writes == 2);
	}
	reset(); data_bytes = 0;
	run("EEPROM_CONFIG_FAILED"); assert(!reads && !writes);
	reset(); data_bytes = EepromMaxDataBytes + 1;
	run("EEPROM_CONFIG_FAILED"); assert(!reads && !writes);

	reset(); prepare_error = -ENODEV;
	run("EEPROM_CONFIG_FAILED"); assert(!reads && !writes);
	reset(); fail_read = 1;
	run("EEPROM_READ_FAILED"); assert(!writes);
	reset(); protected_page = true;
	run("EEPROM_VERIFY_FAILED"); assert(writes == 2 && reads == 3);
	assert(memcmp(page, initial, sizeof(page)) == 0); // ACK alone never passes.
	reset(); partial_write = true; fail_write = 1;
	run("EEPROM_WRITE_FAILED"); assert(writes == 2);
	assert(memcmp(page, initial, sizeof(page)) == 0);
	reset(); fail_read = 2;
	run("EEPROM_READ_FAILED"); assert(writes == 2 && reads == 3);
	assert(memcmp(page, initial, sizeof(page)) == 0);
	reset(); corrupt_read = 2;
	const auto mismatch = run("EEPROM_VERIFY_FAILED");
	assert(strstr(mismatch.text, "data_offset=3"));
	assert(memcmp(page, initial, sizeof(page)) == 0);
	reset(); fail_write = 2;
	run("EEPROM_RESTORE_FAILED"); assert(reads == 3); // Verify even a reported write failure.
	reset(); fail_read = 3;
	run("EEPROM_RESTORE_FAILED");
	reset(); corrupt_read = 3;
	run("EEPROM_RESTORE_FAILED");
	reset(); expire_after_write = true;
	run("EXEC_TIMEOUT"); assert(writes == 2 && reads == 3);
	assert(memcmp(page, initial, sizeof(page)) == 0);
	reset(); overlap = true;
	run("OK"); assert(writes == 2 && reads == 3);

	reset();
	char app[] = "prodtest", command[] = "eeprom", extra[] = "extra";
	char *args[] = {app, command, extra, nullptr};
	assert(strcmp(eeprom_request(3, args).status, "INVALID_COMMAND") == 0);
	assert(strcmp(eeprom_request(2, args, now).status, "EXEC_TIMEOUT") == 0);
	assert(!reads && !writes);
}
