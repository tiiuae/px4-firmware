// Exercise the real service/adapter against BBNSM MMIO and monotonic-clock fixtures.
#include "../rtc.hpp"
#include <arm_internal.h>
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <vector>

static constexpr uintptr_t Control = 0x44440008, Low = 0x44440040, High = 0x44440044;
static uint64_t now, counter;
static uint32_t control;
static unsigned reads, counter_writes;
static bool torn_read, unstable, reject_stop, reject_start, discard_time, expire_on_write;
static std::vector<uintptr_t> writes;

uint64_t hrt_absolute_time() { return now++; }

uint32_t getreg32(uintptr_t address)
{
	++reads;
	if (address == Control) { return control; }
	if (address == High) { return uint32_t(counter >> 32) | 0xffff8000U; }
	assert(address == Low);
	if (torn_read) { ++counter; torn_read = false; }
	if (unstable) { counter += 32768; }
	return uint32_t(counter);
}

void putreg32(uint32_t value, uintptr_t address)
{
	writes.push_back(address);
	if (address == Control) {
		assert((value & ~3U) == (control & ~3U)); // Preserve PMIC, alarm, calibration.
		assert((value & 3) == 1 || (value & 3) == 2);
		if ((value & 3) == 1 && reject_stop) { return; }
		if ((value & 3) == 2 && reject_start) { return; }
		control = value;
		return;
	}
	assert((control & 3) == 1); // Never program a running counter.
	++counter_writes;
	if (expire_on_write) { now += 100000; }
	if (discard_time) { return; }
	if (address == High) {
		assert(value <= 0x7fff);
		counter = (uint64_t(value) << 32) | uint32_t(counter);
	} else {
		assert(address == Low);
		counter = (counter & 0x7fff00000000ULL) | value;
	}
}

static void reset(bool running = true)
{
	now = 1000;
	counter = (uint64_t(1794214114) << 15) | 12345;
	control = 0x01a01214U | (running ? 2 : 1);
	reads = counter_writes = 0;
	torn_read = unstable = reject_stop = reject_start = discard_time = expire_on_write = false;
	writes.clear();
}

int main()
{
	uint32_t seconds = 0;
	bool running = false;
	reset();
	assert(prodtest::rtc_get(seconds, running, now + 1000) == 0);
	assert(seconds == 1794214114 && running && writes.empty());
	counter += 10 * 32768;
	assert(prodtest::rtc_get(seconds, running, now + 1000) == 0 && seconds == 1794214124);
	reset(false);
	assert(prodtest::rtc_get(seconds, running, now + 1000) == 0 && !running && writes.empty());

	reset();
	counter = (uint64_t(0x1234) << 32) | UINT32_MAX;
	torn_read = true; // Low word rolls over between the first high and low reads.
	assert(prodtest::rtc_get(seconds, running, now + 1000) == 0);
	assert(seconds == uint32_t(counter >> 15) && reads >= 7);
	reset();
	unstable = true;
	assert(prodtest::rtc_get(seconds, running, now + 1000) == -ETIMEDOUT && writes.empty());

	for (uint32_t value : {0U, 1U, 0x1ffffU, 0x20000U, 0x80000000U, UINT32_MAX}) {
		for (bool enabled : {false, true}) {
			reset(enabled);
			assert(prodtest::rtc_set(value, now + 1000) == 0);
			assert(counter == uint64_t(value) << 15 && (control & 3) == 2);
			assert(writes == std::vector<uintptr_t>({Control, High, Low, Control}));
			assert(prodtest::rtc_get(seconds, running, now + 1000) == 0 && seconds == value && running);
		}
	}

	reset();
	const uint64_t before = counter;
	reject_stop = true;
	assert(prodtest::rtc_set(42, now + 1000) == -ETIMEDOUT);
	assert(counter == before && counter_writes == 0 && (control & 3) == 2);
	assert(writes == std::vector<uintptr_t>({Control, Control}));
	reset();
	reject_start = true;
	assert(prodtest::rtc_set(42, now + 1000) == -EIO);
	assert(counter == uint64_t(42) << 15 && (control & 3) == 1);
	reset();
	expire_on_write = true;
	assert(prodtest::rtc_set(42, now + 1000) == -ETIMEDOUT);
	assert(counter == uint64_t(42) << 15 && (control & 3) == 2); // Restart despite timeout.
	reset();
	assert(prodtest::rtc_set(42, now) == -ETIMEDOUT && writes.empty() && reads == 0);
	assert(prodtest::rtc_get(seconds, running, now) == -ETIMEDOUT && reads == 0);
	for (unsigned invalid : {0U, 3U}) {
		reset();
		control = (control & ~3U) | invalid;
		assert(prodtest::rtc_set(42, now + 1000) == -EIO && writes.empty());
		assert(prodtest::rtc_get(seconds, running, now + 1000) == -EIO && writes.empty());
	}

	char app[] = "prodtest", rtc[] = "rtc", set[] = "set", value[] = "42";
	char *args[] = {app, rtc, set, value, nullptr};
	reset();
	discard_time = true;
	const auto failed = prodtest::rtc_request(4, args);
	assert(strcmp(failed.status, "RTC_FAILED") == 0 && (control & 3) == 2);
	reset();
	const auto success = prodtest::rtc_request(4, args);
	assert(strcmp(success.status, "OK") == 0);
	assert(strcmp(success.text, "RTC BBNSM: epoch_seconds=42 running=1") == 0);
}
