// Exercise the actual service against Linux PTYs. Fault injection wraps external
// system calls; no production test commands or implementation logic are replaced.
#include "../uart.hpp"
#include "../uart_platform.hpp"
#include <assert.h>
#include <atomic>
#include <chrono>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

static char paths[2][80];
static std::atomic<int> uart_fd {-1};
static std::atomic<bool> alive {false}, hold_setup {false}, hold_exit {false};
static std::atomic<bool> setup_entered {false}, detached {false};
static std::thread worker;
static bool fail_spawn, fail_open, fail_getattr;
static std::atomic<bool> fail_setattr {false}, fail_restore {false}, fail_close {false};
static std::atomic<bool> fail_flush_once {false}, fail_flush_always {false};
static std::atomic<bool> fail_io {false}, stall_write {false};
static std::atomic<unsigned> write_calls {0};
static bool partial_io;
static unsigned spawns;

uint64_t hrt_absolute_time()
{
	return std::chrono::duration_cast<std::chrono::microseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
}

const prodtest::UartPort *prodtest::uart_ports(size_t &count)
{
	static const UartPort ports[] {{"LPUART1", paths[0]}, {"LPUART10", paths[1]}};
	count = 2;
	return ports;
}

int prodtest::uart_spawn(int (*entry)(int, char **))
{
	if (fail_spawn) { return -ENOMEM; }
	assert(!worker.joinable());
	++spawns;
	alive = true;
	detached = false;
	worker = std::thread([entry]() {
		entry(0, nullptr);
		while (hold_exit) { usleep(1000); }
		alive = false;
	});
	return 42;
}

bool prodtest::uart_task_running(int task)
{
	if (task < 0) { return false; }
	if (alive) { return true; }
	if (worker.joinable()) { worker.join(); }
	return false;
}

int prodtest::uart_detach_stdio()
{
	setup_entered = true;
	while (hold_setup) { usleep(1000); }
	detached = true;
	return 0; // Host threads share stdio; actual NuttX adapter is tested separately.
}

extern "C" int __real_open(const char *, int, ...);
extern "C" int __wrap_open(const char *path, int flags, ...)
{
	const bool uart = strcmp(path, paths[0]) == 0 || strcmp(path, paths[1]) == 0;
	if (uart) {
		assert(detached && uart_fd < 0);
		assert(flags & O_NONBLOCK);
		if (fail_open) { errno = EACCES; return -1; }
	}
	const int fd = __real_open(path, flags);
	if (uart) { uart_fd = fd; }
	return fd;
}
extern "C" int __real_tcgetattr(int, struct termios *);
extern "C" int __wrap_tcgetattr(int fd, struct termios *settings)
{
	if (fd == uart_fd && fail_getattr) { errno = EIO; return -1; }
	return __real_tcgetattr(fd, settings);
}
extern "C" int __real_tcsetattr(int, int, const struct termios *);
extern "C" int __wrap_tcsetattr(int fd, int action, const struct termios *settings)
{
	if (fd == uart_fd && (fail_setattr.exchange(false) || fail_restore)) { errno = EIO; return -1; }
	return __real_tcsetattr(fd, action, settings);
}
extern "C" int __real_close(int);
extern "C" int __real_tcflush(int, int);
extern "C" int __wrap_tcflush(int fd, int selector)
{
	if (fd == uart_fd && (fail_flush_once.exchange(false) || fail_flush_always)) { errno = EIO; return -1; }
	return __real_tcflush(fd, selector);
}
extern "C" int __wrap_close(int fd)
{
	const bool uart = fd == uart_fd;
	const int result = __real_close(fd);
	if (uart) {
		uart_fd = -1;
		if (fail_close) { errno = EIO; return -1; }
	}
	return result;
}
extern "C" ssize_t __real_write(int, const void *, size_t);
extern "C" ssize_t __wrap_write(int fd, const void *bytes, size_t count)
{
	if (fd == uart_fd) {
		if (fail_io) { errno = EIO; return -1; }
		if (stall_write) { errno = EAGAIN; return -1; }
		if (partial_io) {
			const unsigned call = write_calls++;
			if (call % 7 == 0) { errno = EINTR; return -1; }
			if (call % 7 == 1) { errno = EAGAIN; return -1; }
			if (count > 17) { count = 17; }
		}
	}
	return __real_write(fd, bytes, count);
}

static prodtest::UartReply request(std::vector<std::string> words, const char *expected = "OK", uint64_t deadline = 0)
{
	words.insert(words.begin(), {"prodtest", "uart"});
	std::vector<char *> args;
	for (auto &word : words) { args.push_back(&word[0]); }
	args.push_back(nullptr);
	const auto reply = prodtest::uart_request(words.size(), args.data(), deadline);
	if (strcmp(reply.status, expected) != 0) {
		fprintf(stderr, "Expected %s, got %s: %s\n", expected, reply.status, reply.text);
		abort();
	}
	return reply;
}

static void contains(const prodtest::UartReply &reply, const char *text)
{
	assert(strstr(reply.text, text));
}

static int make_pty(unsigned index)
{
	int master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
	assert(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
	strncpy(paths[index], ptsname(master), sizeof(paths[index]) - 1);
	return master;
}

static void exchange(int master, unsigned sequence = 0)
{
	unsigned char bytes[513], echoed[sizeof(bytes)];
	for (unsigned i = 0; i < sizeof(bytes); ++i) { bytes[i] = (i + sequence) & 255; }
	assert(write(master, bytes, sizeof(bytes)) == sizeof(bytes));
	size_t total = 0;
	const uint64_t deadline = hrt_absolute_time() + 2000000;
	while (total < sizeof(bytes)) {
		assert(hrt_absolute_time() < deadline);
		const ssize_t count = read(master, echoed + total, sizeof(echoed) - total);
		if (count > 0) { total += count; }
		else { assert(count < 0 && errno == EAGAIN); usleep(1000); }
	}
	assert(memcmp(bytes, echoed, sizeof(bytes)) == 0);
}

static void wait_worker_cleanup()
{
	const uint64_t deadline = hrt_absolute_time() + 2500000;
	while (alive) { assert(hrt_absolute_time() < deadline); usleep(1000); }
	if (worker.joinable()) { worker.join(); }
}

static unsigned descriptor_count()
{
	DIR *dir = opendir("/proc/self/fd");
	assert(dir);
	unsigned count = 0;
	while (const auto *entry = readdir(dir)) {
		if (entry->d_name[0] != '.') { ++count; }
	}
	closedir(dir);
	return count;
}

int main(int argc, char **argv)
{
	const int masters[] {make_pty(0), make_pty(1)};
	const int settings_fd = __real_open(paths[0], O_RDWR | O_NOCTTY | O_NONBLOCK);
	assert(settings_fd >= 0);
	struct termios original {};
	assert(tcgetattr(settings_fd, &original) == 0);
	original.c_lflag |= ICANON | ECHO;
	original.c_iflag |= IXON | ICRNL;
	assert(tcsetattr(settings_fd, TCSANOW, &original) == 0);
	assert(tcgetattr(settings_fd, &original) == 0);
	const unsigned descriptors = descriptor_count();
	if (argc > 1 && strcmp(argv[1], "cleanup") == 0) {
		request({"start", "LPUART1"});
		fail_restore = true;
		contains(request({"stop"}, "OPERATION_FAILED"), "Cleanup errno: 5");
		assert(uart_fd < 0 && !alive);
		request({"start", "LPUART10"}, "OPERATION_FAILED");
		contains(request({"status"}, "OPERATION_FAILED"), "UART echo: error");
	} else if (argc > 1 && strcmp(argv[1], "close") == 0) {
		request({"start", "LPUART1"});
		fail_close = true;
		request({"stop"}, "OPERATION_FAILED");
		assert(uart_fd < 0 && !alive);
		request({"start", "LPUART10"}, "OPERATION_FAILED");
	} else if (argc > 1 && strcmp(argv[1], "flush") == 0) {
		request({"start", "LPUART1"});
		fail_flush_always = true;
		request({"stop"}, "OPERATION_FAILED");
		assert(uart_fd < 0 && !alive);
		request({"start", "LPUART10"}, "OPERATION_FAILED");
	} else {
		contains(request({"status"}), "Active port: none");
		contains(request({"list"}), "LPUART10");
		request({"stop"});
		for (const char *failure : {"spawn", "open", "getattr", "setattr", "flush"}) {
			fail_spawn = strcmp(failure, "spawn") == 0;
			fail_open = strcmp(failure, "open") == 0;
			fail_getattr = strcmp(failure, "getattr") == 0;
			fail_setattr = strcmp(failure, "setattr") == 0;
			fail_flush_once = strcmp(failure, "flush") == 0;
			request({"start", "LPUART1"}, "OPERATION_FAILED");
			assert(uart_fd < 0 && !alive);
			request({"stop"});
		}
		fail_spawn = fail_open = fail_getattr = false;
		request({"start", "LPUART1"});
		partial_io = true;
		struct termios raw {};
		assert(tcgetattr(settings_fd, &raw) == 0);
		assert(raw.c_iflag == 0 && raw.c_oflag == 0 && raw.c_lflag == 0);
		assert((raw.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) == CS8);
		assert(cfgetispeed(&raw) == B115200 && cfgetospeed(&raw) == B115200);
		exchange(masters[0]);
		contains(request({"status"}), "RX bytes: 513");
		contains(request({"status"}), "TX bytes: 513");
		const unsigned launches = spawns;
		request({"start", "LPUART1"});
		assert(spawns == launches);
		contains(request({"status"}), "RX bytes: 513");
		for (auto bad : {std::vector<std::string>{"start", "LPUART12"}, {"start"}, {"start", "LPUART1", "--baud", "0"},
			{"start", "LPUART1", "--baud", "99999999999999999999999"}, {"stop", "LPUART1"}, {"status", "extra"}}) {
			request(bad, "INVALID_COMMAND");
			contains(request({"status"}), "Active port: LPUART1");
		}
		const auto switched = request({"start", "LPUART10"});
		contains(switched, "Previous: LPUART1 RX=513 TX=513");
		exchange(masters[1], 17);
		request({"start", "LPUART10", "--baud", "57600"});
		contains(request({"status"}), "Baud: 57600");
		contains(request({"status"}), "RX bytes: 0");
		request({"stop"});
		assert(uart_fd < 0 && !alive);
		struct termios restored {};
		assert(tcgetattr(settings_fd, &restored) == 0);
		assert(restored.c_iflag == original.c_iflag && restored.c_oflag == original.c_oflag);
		assert(restored.c_lflag == original.c_lflag && restored.c_cflag == original.c_cflag);
		assert(cfgetispeed(&restored) == cfgetispeed(&original));
		assert(memcmp(restored.c_cc, original.c_cc, sizeof(original.c_cc)) == 0);

		// New-open failure after a valid switch leaves the old port closed.
		request({"start", "LPUART1"});
		fail_open = true;
		request({"start", "LPUART10"}, "OPERATION_FAILED");
		assert(uart_fd < 0 && !alive);
		fail_open = false;

		// Startup timeout and a simultaneous stop cannot lose task ownership.
		hold_setup = true;
		setup_entered = false;
		std::thread starting([]() { request({"start", "LPUART1"}, "EXEC_TIMEOUT", hrt_absolute_time() + 50000); });
		while (!setup_entered) { usleep(1000); }
		request({"stop"}, "BUSY");
		starting.join();
		contains(request({"status"}), "UART echo: stopping");
		hold_setup = false;
		request({"stop"});

		// Resource cleanup alone is insufficient: acknowledge stop only after exit.
		request({"start", "LPUART1"});
		hold_exit = true;
		request({"stop"}, "EXEC_TIMEOUT", hrt_absolute_time() + 50000);
		contains(request({"status"}), "UART echo: stopping");
		assert(alive && uart_fd < 0);
		hold_exit = false;
		contains(request({"stop"}), "UART echo: stopped");

		for (bool stall : {false, true}) {
			request({"start", "LPUART1"});
			fail_io = !stall;
			stall_write = stall;
			assert(write(masters[0], "x", 1) == 1);
			wait_worker_cleanup();
			contains(request({"status"}, "OPERATION_FAILED"), stall ? "I/O errno: 110" : "I/O errno: 5");
			fail_io = stall_write = false;
			request({"stop"});
		}
		for (unsigned i = 0; i < 50; ++i) {
			request({"start", "LPUART1"});
			exchange(masters[0], i);
			contains(request({"stop"}), "Active port: none");
			assert(uart_fd < 0 && !alive);
		}
	}
	assert(descriptor_count() == descriptors);
	close(settings_fd);
	close(masters[0]);
	close(masters[1]);
}
