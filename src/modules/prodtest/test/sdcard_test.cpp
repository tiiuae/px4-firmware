// Exercise the real SD diagnostic with native host files and injected syscall failures.
#include "../sdcard.hpp"
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/magic.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <unistd.h>
#include <algorithm>
#include <string>

static constexpr char Device[] = "/dev/mmcsd0";
static constexpr char Mountpoint[] = "/fs/microsd";
static constexpr char Filename[] = "/fs/microsd/prodtest_sdcard.tmp";
static char host_file[128];
static std::string fault;
static uint64_t now;
static int writer = -1, reader = -1;
static unsigned mounts, unmounts, removals, passes;
static bool active, overlap;
static char app[] = "prodtest", command[] = "sdcard";
static char *args[] = {app, command, nullptr};

uint64_t hrt_absolute_time() { return now; }

int prodtest::sdcard_bus_state(SdcardBusState &state)
{
	assert(active && passes == 0);
	state.width = fault == "bus_width" ? 1 : 4;
	state.clock_hz = fault == "bus_clock" ? 24750000 : 49500000;
	return fault == "bus" ? -EIO : 0;
}

extern "C" {
int __real_open(const char *, int, ...);
int __real_close(int);
int __real_stat(const char *, struct stat *);
int __real_fstat(int, struct stat *);
ssize_t __real_write(int, const void *, size_t);
ssize_t __real_read(int, void *, size_t);
int __real_fsync(int);
int __real_unlink(const char *);

int __wrap_stat(const char *path, struct stat *info)
{
	if (strcmp(path, Device) != 0) { return __real_stat(path, info); }
	if (fault == "device") { errno = ENOENT; return -1; }
	memset(info, 0, sizeof(*info));
	info->st_mode = fault == "device_type" ? S_IFREG : S_IFBLK;
	return 0;
}

int __wrap_statfs(const char *path, struct statfs *info)
{
	assert(strcmp(path, Mountpoint) == 0);
	if (fault == "statfs") { errno = EIO; return -1; }
	if (fault == "already_mounted" || fault == "pseudo") {
		info->f_type = fault == "pseudo" ? PROC_SUPER_MAGIC : MSDOS_SUPER_MAGIC;
		return 0;
	}
	errno = ENOENT;
	return -1;
}

int __wrap_mount(const char *source, const char *target, const char *type, unsigned long flags, const void *data)
{
	assert(!active && strcmp(source, Device) == 0 && strcmp(target, Mountpoint) == 0);
	assert(strcmp(type, "vfat") == 0 && flags == 0 && data == nullptr);
	++mounts;
	if (fault == "mount") { errno = EINVAL; return -1; }
	active = true;
	return 0;
}

int __wrap_umount(const char *target)
{
	assert(active && writer == -1 && reader == -1 && strcmp(target, Mountpoint) == 0);
	++unmounts;
	if (fault == "unmount" || fault == "cleanup") { errno = EBUSY; return -1; }
	active = false;
	return 0;
}

int __wrap_open(const char *path, int flags, ...)
{
	mode_t mode = 0;
	if (flags & O_CREAT) {
		va_list ap;
		va_start(ap, flags);
		mode = va_arg(ap, int);
		va_end(ap);
	}
	if (strcmp(path, Filename) != 0) { return __real_open(path, flags, mode); }
	assert(active);
	if (flags & O_CREAT) {
		assert((flags & O_TRUNC) && !(flags & O_EXCL) && mode == 0600);
		if (fault == "create") { errno = EACCES; return -1; }
		writer = __real_open(host_file, flags, mode);
		if (writer >= 0) { ++passes; }
		return writer;
	}
	assert(writer == -1 && flags == O_RDONLY);
	if (fault == "reopen") { errno = EIO; return -1; }
	reader = __real_open(host_file, flags);
	return reader;
}

ssize_t __wrap_write(int fd, const void *buffer, size_t count)
{
	if (fd != writer) { return __real_write(fd, buffer, count); }
	if (overlap) {
		overlap = false;
		assert(strcmp(prodtest::sdcard_request(2, args).status, "BUSY") == 0);
	}
	if (fault == "write" || fault == "cleanup") { errno = ENOSPC; return -1; }
	if (fault == "zero_write") { return 0; }
	if (fault == "lost_data" || fault == "flush_close") { return count; }
	if (fault == "timeout") { now += 10000001; }
	if (fault == "partial") { count = std::min(count, size_t(17)); }
	return __real_write(fd, buffer, count);
}

int __wrap_fsync(int fd)
{
	assert(fd == writer);
	if (fault == "fsync" || fault == "flush_close") { errno = EIO; return -1; }
	return __real_fsync(fd);
}

int __wrap_close(int fd)
{
	const bool writing = fd == writer;
	const bool reading = fd == reader;
	if (writing) { writer = -1; }
	if (reading) { reader = -1; }
	const int rc = __real_close(fd);
	if (writing && (fault == "write_close" || fault == "flush_close")) { errno = ENOSPC; return -1; }
	if (reading && fault == "read_close") { errno = EBADF; return -1; }
	// Make failure diagnostics prove they saved errno before subsequent calls.
	errno = EDOM;
	return rc;
}

int __wrap_fstat(int fd, struct stat *info)
{
	if (fd == reader && fault == "fstat") { errno = EIO; return -1; }
	return __real_fstat(fd, info);
}

ssize_t __wrap_read(int fd, void *buffer, size_t count)
{
	if (fd != reader) { return __real_read(fd, buffer, count); }
	if (fault == "read") { errno = EIO; return -1; }
	if (fault == "eof") { return 0; }
	if (fault == "partial") { count = std::min(count, size_t(13)); }
	const ssize_t rc = __real_read(fd, buffer, count);
	if (fault == "compare" && passes == 2 && rc > 0) { static_cast<unsigned char *>(buffer)[0] ^= 0x80; }
	return rc;
}

int __wrap_unlink(const char *path)
{
	if (strcmp(path, Filename) != 0) { return __real_unlink(path); }
	assert(active && writer == -1 && reader == -1);
	++removals;
	if (fault == "unlink" || fault == "cleanup") { errno = EIO; return -1; }
	return __real_unlink(host_file);
}
}

static prodtest::SdcardReply run(const char *failure = "", uint64_t deadline = 0)
{
	__real_unlink(host_file);
	fault = failure;
	now = 1000000;
	writer = reader = -1;
	mounts = unmounts = removals = passes = 0;
	active = false;
	const auto reply = prodtest::sdcard_request(2, args, deadline);
	assert(writer == -1 && reader == -1);
	assert(strlen(reply.text) < sizeof(reply.text) - 1);
	assert(strstr(reply.text, "elapsed_ms=") != nullptr);
	return reply;
}

int main()
{
	char directory[] = "/tmp/prodtest-sdcard-XXXXXX";
	assert(mkdtemp(directory));
	snprintf(host_file, sizeof(host_file), "%s/test", directory);
	assert(strcmp(prodtest::sdcard_request(1, args).status, "INVALID_COMMAND") == 0);
	assert(mounts == 0);
	for (const char *mode : {"", "partial", "pseudo"}) {
		overlap = true;
		const auto reply = run(mode);
		assert(strcmp(reply.status, "OK") == 0);
		assert(strstr(reply.text, "pass=2 written=65537 size=65537 compared=131074"));
		assert(strstr(reply.text, "bus_width=4 clock_hz=49500000"));
		assert(mounts == 1 && unmounts == 1 && removals == 2 && passes == 2 && !active);
		assert(access(host_file, F_OK) == -1);
	}
	for (const char *stage : {"device", "device_type", "statfs", "already_mounted", "mount", "bus", "bus_width", "bus_clock", "create", "write",
				 "fsync", "write_close", "reopen", "fstat", "read", "read_close", "compare", "unlink", "unmount"}) {
		const auto reply = run(stage);
		assert(strcmp(reply.status, "SDCARD_FAILED") == 0);
		assert(strstr(reply.text, (std::string("stage=") + stage + " ").c_str()));
		if (strcmp(stage, "device") == 0) {
			assert(strstr(reply.text, "stage=device rc=-1 errno=2 (SD card not detected)"));
			assert(mounts == 0 && unmounts == 0 && removals == 0);
		}
		if (mounts && strcmp(stage, "mount") != 0) { assert(unmounts == 1); }
		if (strcmp(stage, "already_mounted") == 0) { assert(mounts == 0 && unmounts == 0 && removals == 0); }
		if (strncmp(stage, "bus", 3) == 0) {
			assert(passes == 0 && removals == 0 && unmounts == 1);
			if (strcmp(stage, "bus_width") == 0) { assert(strstr(reply.text, "bus_width=1 clock_hz=49500000")); }
			if (strcmp(stage, "bus_clock") == 0) { assert(strstr(reply.text, "bus_width=4 clock_hz=24750000")); }
		}
		if (strcmp(stage, "compare") == 0) {
			assert(strstr(reply.text, "pass=2") && strstr(reply.text, "expected=ff actual=7f"));
		}
	}
	assert(strstr(run("lost_data").text, "stage=size rc=0 errno=0"));
	assert(strstr(run("zero_write").text, "stage=write rc=0 errno=0"));
	const auto hidden_error = run("flush_close");
	assert(strstr(hidden_error.text, "stage=fsync rc=-1 errno=5"));
	assert(strstr(hidden_error.text, "size=0"));
	assert(strstr(hidden_error.text, "fsync_errno=5 wclose_errno=28"));
	const auto cleanup = run("cleanup");
	assert(strstr(cleanup.text, "stage=write rc=-1 errno=28"));
	assert(strstr(cleanup.text, "unlink_errno=5 umount_errno=16 owned_file_left=1"));
	assert(active && access(host_file, F_OK) == 0);
	assert(strcmp(run("timeout").status, "EXEC_TIMEOUT") == 0);
	assert(unmounts == 1 && removals == 1);
	assert(strcmp(run("", 999999).status, "EXEC_TIMEOUT") == 0 && mounts == 0);

	// An interrupted run's scratch file is truncated; old contents cannot mask lost writes.
	for (const char *mode : {"", "lost_data"}) {
		run();
		passes = 0;
		const int fd = __real_open(host_file, O_CREAT | O_WRONLY, 0600);
		assert(fd >= 0 && ftruncate(fd, 70000) == 0 && __real_close(fd) == 0);
		fault = mode;
		const auto stale = prodtest::sdcard_request(2, args);
		if (fault.empty()) {
			assert(strcmp(stale.status, "OK") == 0);
			assert(strstr(stale.text, "pass=2 written=65537 size=65537 compared=131074"));
		} else {
			assert(strcmp(stale.status, "SDCARD_FAILED") == 0);
			assert(strstr(stale.text, "stage=size rc=0 errno=0"));
		}
		assert(access(host_file, F_OK) == -1 && !active);
	}
	assert(rmdir(directory) == 0);
	puts("SD card: real file I/O, patterns, partial I/O, hidden flush/close failures, ownership and cleanup passed");
}
