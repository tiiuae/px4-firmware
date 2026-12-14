/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
/**
 * @file sdcard.cpp
 * Exercise the SD interface through native filesystem calls, with checked
 * writes, readback and cleanup. No shell commands or driver workarounds are used.
 */
#include "sdcard.hpp"

#include <drivers/drv_hrt.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <unistd.h>

namespace prodtest
{
namespace
{
constexpr char Device[] = "/dev/mmcsd0";
constexpr char Mountpoint[] = "/fs/microsd";
constexpr char Filename[] = "/fs/microsd/prodtest_sdcard.tmp";
/** Cross multiple 512-byte blocks and exercise a final partial block. */
constexpr unsigned FileBytes = 65537;
pthread_mutex_t sdcard_mutex = PTHREAD_MUTEX_INITIALIZER;

/**
 * Try to serialize SD test requests without waiting behind a blocking driver.
 * The caller returns BUSY when acquired is false. This mutex does not protect
 * against other applications; exclusive card access is a caller precondition.
 */
struct Guard {
	bool acquired{pthread_mutex_trylock(&sdcard_mutex) == 0};
	/** Release ownership only when this invocation acquired it. */
	~Guard() { if (acquired) { pthread_mutex_unlock(&sdcard_mutex); } }
};

/** Bounded diagnostics accumulated until cleanup completes; errno fields use zero for no recorded error. */
struct Report {
	const char *status{"OK"};
	const char *stage{"complete"};
	int error{0};
	long result{0};
	unsigned pass{0};
	unsigned written{0};
	unsigned compared{0};
	long size{-1};
	unsigned offset{0};
	unsigned expected{0};
	unsigned actual{0};
	int sync_error{0};
	int write_close{0};
	int read_close{0};
	int unlink_error{0};
	int unmount_error{0};

	/**
	 * Preserve the original failure so later diagnostic or cleanup errors do not hide it.
	 *
	 * @param where Static name of the failed stage, retained until reply formatting.
	 * @param rc Operation result; for a size mismatch, the observed length in bytes.
	 * @param saved_errno Errno captured at failure, or zero for a logical mismatch.
	 * @param code Static result status, normally SDCARD_FAILED or EXEC_TIMEOUT.
	 */
	void fail(const char *where, long rc, int saved_errno, const char *code = "SDCARD_FAILED")
	{
		if (strcmp(status, "OK") == 0) {
			status = code;
			stage = where;
			result = rc;
			error = saved_errno;
		}
	}

	/**
	 * Stop further test work when its budget expires, retaining any earlier failure.
	 *
	 * @param deadline Absolute hrt time in microseconds.
	 * @return True when the deadline has been reached, regardless of earlier errors.
	 *
	 * This check cannot interrupt blocking driver calls. Cleanup remains mandatory
	 * after expiry, so the budget is not a hard execution-time limit.
	 */
	bool expired(uint64_t deadline)
	{
		if (hrt_absolute_time() < deadline) { return false; }

		fail("deadline", -1, ETIMEDOUT, "EXEC_TIMEOUT");
		return true;
	}
};

/**
 * Generate a repeatable byte without storing a reference copy of the test file.
 * Folding higher offset bits changes the pattern between 512-byte blocks;
 * inversion exercises both bit states at each offset across the two passes.
 *
 * @param offset Zero-based byte offset within the file.
 * @param pass Pattern number, one or two; pass two inverts pass one.
 * @return Expected byte used for both writing and readback comparison.
 */
uint8_t pattern(unsigned offset, unsigned pass)
{
	return static_cast<uint8_t>((offset ^ (offset >> 8) ^ (offset >> 16)) ^ (pass == 2 ? 0xff : 0));
}

/**
 * Write, explicitly synchronize, close, reopen and compare one complete pattern.
 *
 * @param fd Owned write descriptor, consumed even on error; never retried after close.
 * @param[in,out] report Pass number on entry; receives counts and failure details.
 * @param deadline Cooperative absolute deadline in microseconds.
 *
 * Requires the caller's SD lock and a mounted filesystem. The descriptor must
 * refer to the freshly truncated scratch file. Positive short transfers are
 * completed; zero progress fails rather than looping indefinitely.
 *
 * Explicit fsync and checked close expose errors that a successful write alone
 * can hide. Reopen/stat still run after write/flush/close failure to diagnose
 * zero-length or partial files; comparisons only run while the report is OK.
 * The per-pass written/size fields are reset; compared accumulates both passes.
 * All acquired descriptors are closed once, including on failure or expiry.
 * The caller removes the file and unmounts. Readback is not a power-loss
 * persistence check and can still be affected by filesystem or card caches.
 */
void verify_pass(int fd, Report &report, uint64_t deadline)
{
	uint8_t buffer[512];
	report.written = 0;
	report.size = -1;

	while (report.written < FileBytes && !report.expired(deadline)) {
		unsigned count = FileBytes - report.written;

		if (count > sizeof(buffer)) { count = sizeof(buffer); }

		for (unsigned i = 0; i < count; ++i) { buffer[i] = pattern(report.written + i, report.pass); }

		const ssize_t rc = write(fd, buffer, count);
		const int error = rc < 0 ? errno : 0;

		if (rc <= 0 || static_cast<size_t>(rc) > count) {
			report.offset = report.written;
			report.fail("write", rc, error);
			break;
		}

		report.written += rc;
	}

	const int sync_rc = fsync(fd);
	report.sync_error = sync_rc < 0 ? errno : 0;

	if (sync_rc < 0) { report.fail("fsync", sync_rc, report.sync_error); }

	const int close_rc = close(fd);
	report.write_close = close_rc < 0 ? errno : 0;

	if (close_rc < 0) { report.fail("write_close", close_rc, report.write_close); }

	fd = open(Filename, O_RDONLY);

	if (fd < 0) { report.fail("reopen", fd, errno); return; }

	struct stat info {};
	const int stat_rc = fstat(fd, &info);

	if (stat_rc < 0) {
		report.fail("fstat", stat_rc, errno);

	} else {
		report.size = info.st_size;

		if (!S_ISREG(info.st_mode) || info.st_size != FileBytes) { report.fail("size", info.st_size, 0); }
	}

	unsigned offset = 0;

	while (strcmp(report.status, "OK") == 0 && offset < FileBytes && !report.expired(deadline)) {
		unsigned count = FileBytes - offset;

		if (count > sizeof(buffer)) { count = sizeof(buffer); }

		const ssize_t rc = read(fd, buffer, count);
		const int error = rc < 0 ? errno : 0;

		if (rc <= 0 || static_cast<size_t>(rc) > count) {
			report.offset = offset;
			report.fail("read", rc, error);
			break;
		}

		for (unsigned i = 0; i < static_cast<unsigned>(rc); ++i) {
			const uint8_t expected = pattern(offset + i, report.pass);

			if (buffer[i] != expected) {
				report.offset = offset + i;
				report.expected = expected;
				report.actual = buffer[i];
				report.fail("compare", 0, 0);
				break;
			}

			++report.compared;
		}

		offset += rc;
	}

	const int read_close_rc = close(fd);
	report.read_close = read_close_rc < 0 ? errno : 0;

	if (read_close_rc < 0) { report.fail("read_close", read_close_rc, report.read_close); }
}
}

/**
 * Run the complete mount, two-pattern verification and cleanup transaction.
 *
 * @param argc Argument count after protocol metadata is removed; must be two.
 * @param argv Non-null argument array containing prodtest and sdcard.
 * @param deadline Absolute hrt time in microseconds; zero selects ten seconds.
 * @return Bounded status and diagnostic text for manual or tagged dispatch.
 *
 * Acquires the SD test mutex, rejects an existing mount and mounts the FAT card
 * itself. Before modifying the scratch file, rejects any bus other than four-bit
 * at nominally 49.5 MHz; normal-speed fallback is insufficient for this fixture
 * check. No other task may access the card during this transaction. Each pass
 * truncates the same reserved scratch filename so interrupted runs do not block
 * the next device or accumulate files. Existing contents of that file are lost.
 *
 * After a successful write open, removal is attempted even when verification
 * fails; only this invocation's mount is unmounted. Cleanup errors fail the test
 * without replacing an earlier error. owned_file_left records an unconfirmed
 * removal, not proof that the file exists. Missing device nodes cannot distinguish
 * physical card absence from initialization failure. No formatting, automatic
 * retry, controller recovery or power cycling is performed.
 */
SdcardReply sdcard_request(int argc, char *argv[], uint64_t deadline)
{
	SdcardReply reply;

	if (argc != 2 || strcmp(argv[1], "sdcard") != 0) {
		reply.status = "INVALID_COMMAND";
		snprintf(reply.text, sizeof(reply.text), "Expected prodtest sdcard without operation arguments");
		return reply;
	}

	Guard guard;

	if (!guard.acquired) {
		reply.status = "BUSY";
		snprintf(reply.text, sizeof(reply.text), "Another SD test is active");
		return reply;
	}

	const uint64_t start = hrt_absolute_time();

	if (!deadline) { deadline = start + 10000000; }

	Report report;
	struct stat device {};
	struct statfs filesystem {};
	bool mounted = false;
	bool created = false;
	SdcardBusState bus;
	const int device_rc = stat(Device, &device);

	if (device_rc < 0) {
		report.fail("device", device_rc, errno);

	} else if (!S_ISBLK(device.st_mode)) {
		report.fail("device_type", -1, ENOTBLK);
	}

	if (strcmp(report.status, "OK") == 0 && !report.expired(deadline)) {
		const int rc = statfs(Mountpoint, &filesystem);
		const int error = rc < 0 ? errno : 0;

		// NuttX root pseudo directories use PROC_SUPER_MAGIC (not PROCFS_MAGIC).
		if (rc == 0 && filesystem.f_type != PROC_SUPER_MAGIC) {
			report.fail("already_mounted", -1, EBUSY);

		} else if (rc < 0 && error != ENOENT) {
			report.fail("statfs", rc, error);

		} else {
			const int mount_rc = mount(Device, Mountpoint, "vfat", 0, nullptr);

			if (mount_rc < 0) { report.fail("mount", mount_rc, errno); }
			else { mounted = true; }
		}
	}

	if (mounted && !report.expired(deadline)) {
		const int rc = sdcard_bus_state(bus);

		if (rc < 0) { report.fail("bus", rc, -rc); }
		else if (bus.width != 4) { report.fail("bus_width", bus.width, 0); }
		else if (bus.clock_hz != 49500000) { report.fail("bus_clock", bus.clock_hz, 0); }
	}

	for (unsigned pass = 1; pass <= 2 && strcmp(report.status, "OK") == 0 && !report.expired(deadline); ++pass) {
		report.pass = pass;
		const int fd = open(Filename, O_CREAT | O_TRUNC | O_WRONLY, 0600);

		if (fd < 0) { report.fail("create", fd, errno); break; }

		created = true;
		verify_pass(fd, report, deadline);
		const int rc = unlink(Filename);
		report.unlink_error = rc < 0 ? errno : 0;

		if (rc < 0) { report.fail("unlink", rc, report.unlink_error); }
		else { created = false; }
	}

	// Each scratch file was closed before removal.
	if (mounted) {
		const int rc = umount(Mountpoint);
		report.unmount_error = rc < 0 ? errno : 0;

		if (rc < 0) { report.fail("unmount", rc, report.unmount_error); }
	}

	report.expired(deadline);
	reply.status = report.status;
	const char *error_text = report.error ? strerror(report.error) : "none";

	if (strcmp(report.stage, "device") == 0 && report.error == ENOENT) {
		error_text = "SD card not detected";
	}

	snprintf(reply.text, sizeof(reply.text),
		 "SDCARD: %s stage=%s rc=%ld errno=%d (%.32s)\n"
		 "bus_width=%u clock_hz=%u\n"
		 "pass=%u written=%u size=%ld compared=%u offset=%u expected=%02x actual=%02x\n"
		 "fsync_errno=%d wclose_errno=%d rclose_errno=%d unlink_errno=%d umount_errno=%d owned_file_left=%u elapsed_ms=%llu",
		 report.status, report.stage, report.result, report.error, error_text,
		 bus.width, bus.clock_hz,
		 report.pass, report.written, report.size, report.compared, report.offset, report.expected, report.actual,
		 report.sync_error, report.write_close, report.read_close, report.unlink_error, report.unmount_error,
		 created ? 1u : 0u, static_cast<unsigned long long>((hrt_absolute_time() - start) / 1000));
	return reply;
}
}
