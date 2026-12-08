/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "uart.hpp"
#include "uart_platform.hpp"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <drivers/drv_hrt.h>

namespace prodtest
{
namespace
{
constexpr uint64_t ControlBudgetUs = 2000000;
constexpr uint64_t WriteBudgetUs = 1000000;
enum class Phase { Stopped, Starting, Running, Stopping, Error };
struct Session {
	Phase phase{Phase::Stopped};
	const UartPort *port{nullptr};
	unsigned baud{115200};
	uint64_t rx{0};
	uint64_t tx{0};
	int io_error{0};
	int cleanup_error{0};
	bool stop{false};
	bool done{true};
};
Session session;
int task = -1; // Accessed only under command_mutex; never reused before exit.
pthread_mutex_t command_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;

/** Serialize brief state copies, never holding state_mutex across I/O or waits. */
Session snapshot()
{
	pthread_mutex_lock(&state_mutex);
	const Session value = session;
	pthread_mutex_unlock(&state_mutex);
	return value;
}

/** Translate the deliberately bounded, shared host/firmware baud-rate set. */
speed_t baud_speed(unsigned baud)
{
	switch (baud) {
	case 9600: return B9600;
	case 19200: return B19200;
	case 38400: return B38400;
	case 57600: return B57600;
	case 115200: return B115200;
	case 230400: return B230400;
	case 460800: return B460800;
	case 921600: return B921600;
	default: return 0;
	}
}

/** Parse a supported decimal baud rate without unsigned overflow. */
bool parse_baud(const char *text, unsigned &baud)
{
	unsigned value = 0;

	if (!*text) { return false; }

	for (const char *p = text; *p; ++p) {
		if (*p < '0' || *p > '9' || value > (921600u - (*p - '0')) / 10) { return false; }

		value = value * 10 + (*p - '0');
	}

	baud = value;
	return baud_speed(value) != 0;
}

/** Publish byte counts only for completed read/write system calls. */
void count_bytes(ssize_t received, ssize_t sent)
{
	pthread_mutex_lock(&state_mutex);
	session.rx += received;
	session.tx += sent;
	pthread_mutex_unlock(&state_mutex);
}

/**
 * Echo raw binary data in a separate NuttX task with its own descriptor group.
 *
 * Only this task opens/configures/restores/closes the UART. Poll and nonblocking
 * I/O keep stop responsive. Partial writes are completed before reading another
 * block; a one-second no-progress timeout terminates a stalled transmitter.
 * Stop discards pending data; TX counts mean accepted by write(), not delivery.
 * Cleanup errors remain latched and prevent a new session until reboot.
 */
int echo_task(int, char **)
{
	const Session initial = snapshot();
	int error = -uart_detach_stdio();
	int fd = -1;
	int cleanup = 0;
	struct termios saved {};
	bool have_saved = false;

	if (error == 0) {
		fd = open(initial.port->device, O_RDWR | O_NONBLOCK | O_NOCTTY);

		if (fd < 0) { error = errno; }
	}

	if (error == 0) {
		if (tcgetattr(fd, &saved) < 0) { error = errno; }
		else { have_saved = true; }
	}

	if (error == 0) {
		struct termios raw = saved;
		raw.c_iflag = 0;
		raw.c_oflag = 0;
		raw.c_lflag = 0;
		raw.c_cflag = CS8 | CREAD | CLOCAL;
		raw.c_cc[VMIN] = 0;
		raw.c_cc[VTIME] = 0;
		const speed_t speed = baud_speed(initial.baud);

		if (cfsetispeed(&raw, speed) < 0 || cfsetospeed(&raw, speed) < 0 ||
		    tcsetattr(fd, TCSANOW, &raw) < 0 || tcflush(fd, TCIOFLUSH) < 0) { error = errno; }
	}

	if (error == 0) {
		pthread_mutex_lock(&state_mutex);

		if (!session.stop) { session.phase = Phase::Running; }

		pthread_mutex_unlock(&state_mutex);
	}

	unsigned char buffer[256];
	size_t length = 0;
	size_t offset = 0;
	uint64_t progress = hrt_absolute_time();

	while (error == 0 && !snapshot().stop) {
		struct pollfd event {};
		event.fd = fd;
		event.events = offset < length ? POLLOUT : POLLIN;
		const int ready = poll(&event, 1, 20);

		if (ready < 0) {
			if (errno == EINTR) { continue; }

			error = errno;
			break;
		}

		if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) { error = EIO; break; }

		if (snapshot().stop) { break; }

		if (offset < length) {
			bool advanced = false;
			if (event.revents & POLLOUT) {
				const ssize_t written = write(fd, buffer + offset, length - offset);

				if (written > 0) {
					offset += written;
					count_bytes(0, written);
					progress = hrt_absolute_time();
					advanced = true;

				} else if (written < 0 && errno != EAGAIN && errno != EINTR) { error = errno; }
			}

			if (offset < length && hrt_absolute_time() - progress >= WriteBudgetUs) { error = ETIMEDOUT; }

			// A driver may report writable and still return EAGAIN/zero. Yield
			// rather than spinning at the worker's scheduling priority.
			if (!advanced && ready > 0) { usleep(1000); }

		} else if (event.revents & POLLIN) {
			const ssize_t received = read(fd, buffer, sizeof(buffer));

			if (received > 0) {
				length = received;
				offset = 0;
				count_bytes(received, 0);
				progress = hrt_absolute_time();

			} else if (received < 0 && errno != EAGAIN && errno != EINTR) { error = errno; }
			else { usleep(1000); } // Yield on a spurious readable event.
		}
	}

	if (fd >= 0) {
		// Discard queued test data before restoring old flow-control settings.
		// O_NONBLOCK also prevents NuttX close() from waiting for TX drain.
		if (have_saved) {
			if (tcflush(fd, TCIOFLUSH) < 0) { cleanup = errno; }

			if (tcsetattr(fd, TCSANOW, &saved) < 0 && cleanup == 0) { cleanup = errno; }
		}

		if (close(fd) < 0 && cleanup == 0) { cleanup = errno; }
	}

	pthread_mutex_lock(&state_mutex);
	session.io_error = error;
	session.cleanup_error = cleanup;
	session.done = true;
	session.phase = error || cleanup ? Phase::Error : Phase::Stopping;
	pthread_mutex_unlock(&state_mutex);
	return 0;
}

/**
 * Request exit and confirm both cleanup completion and actual task termination.
 * command_mutex must be held. A timeout preserves ownership/state for later stop.
 */
bool stop_session(uint64_t deadline)
{
	pthread_mutex_lock(&state_mutex);
	session.stop = true;

	if (!session.done) { session.phase = Phase::Stopping; }

	pthread_mutex_unlock(&state_mutex);

	while (!snapshot().done || uart_task_running(task)) {
		if (hrt_absolute_time() >= deadline) { return false; }

		usleep(10000);
	}

	if (snapshot().cleanup_error) { return false; }

	task = -1;
	pthread_mutex_lock(&state_mutex);
	session.phase = Phase::Stopped;
	pthread_mutex_unlock(&state_mutex);
	return true;
}

/** Format retained counters even after cleanup, without claiming physical delivery. */
UartReply describe(const char *status)
{
	const Session value = snapshot();
	const char *phase = "error";

	switch (value.phase) {
	case Phase::Stopped: phase = "stopped"; break;
	case Phase::Starting: phase = "starting"; break;
	case Phase::Running: phase = "running"; break;
	case Phase::Stopping: phase = "stopping"; break;
	case Phase::Error: break;
	}

	UartReply reply;
	reply.status = status;
	snprintf(reply.text, sizeof(reply.text),
		 "UART echo: %s\nActive port: %s\nLast port: %s\nBaud: %u\nRX bytes: %" PRIu64
		 "\nTX bytes: %" PRIu64 "\nI/O errno: %d\nCleanup errno: %d",
		 phase, value.phase == Phase::Stopped ? "none" : (value.port ? value.port->name : "none"),
		 value.port ? value.port->name : "none", value.baud, value.rx, value.tx,
		 value.io_error, value.cleanup_error);
	return reply;
}

/** Constant error response without modifying service state. */
UartReply reject(const char *status, const char *message)
{
	UartReply reply;
	reply.status = status;
	snprintf(reply.text, sizeof(reply.text), "%s", message);
	return reply;
}
}

/**
 * Dispatch a validated UART control action and return text for the caller to emit.
 *
 * Accepts start <LPUARTn> [--baud <rate>], stop, status and list after
 * "prodtest uart". Argument/port validation precedes any session changes.
 * command_mutex grants nonblocking ownership for this call; overlapping control
 * requests return BUSY. state_mutex protects shared worker state and is never
 * held while waiting for initialization, cleanup or task exit.
 *
 * Repeating start on the running port at the same baud preserves its counters.
 * A different port or baud first stops the old worker, restores its UART settings
 * and confirms exit before starting a replacement. A failed replacement does not
 * restart the old port. Successful start acknowledges readiness; the independent
 * echo task then persists beyond this call and any control-shell disconnect.
 * Successful stop confirms cleanup and exit, retaining the last session counters.
 * Status/list also reconcile a completed shutdown or detect unexpected task loss.
 *
 * Control waits use the earlier of the supplied deadline and two seconds from
 * entry. These checks do not preempt driver calls. Startup timeout requests a
 * cooperative stop, but may return while cleanup is pending; callers must inspect
 * status or retry stop. Cleanup errors remain latched and prevent a replacement.
 * No timeout forcibly deletes the worker or claims that pending cleanup finished.
 *
 * @param argc Complete command argument count, including prodtest and uart but
 *             excluding request metadata already removed by the protocol layer.
 * @param argv Non-null command strings; argv[2] selects the action. The strings
 *             are read only and are not retained after return.
 * @param deadline Absolute hrt time in microseconds, or zero to use the local
 *                 two-second control budget; does not limit echo session duration.
 * @return Bounded reply with OK, INVALID_COMMAND, BUSY, OPERATION_FAILED or
 *         EXEC_TIMEOUT status. This function prints nothing and returns no UART
 *         acceptance verdict; the host checks echoed data for correctness.
 */
UartReply uart_request(int argc, char *argv[], uint64_t deadline)
{
	const uint64_t local_deadline = hrt_absolute_time() + ControlBudgetUs;

	if (deadline == 0 || deadline > local_deadline) { deadline = local_deadline; }

	if (argc < 3) { return reject("INVALID_COMMAND", "Expected uart start <LPUARTn> [--baud <rate>], stop, status or list."); }

	const bool start = strcmp(argv[2], "start") == 0;
	const bool stop = strcmp(argv[2], "stop") == 0;
	const bool status = strcmp(argv[2], "status") == 0;
	const bool list = strcmp(argv[2], "list") == 0;
	const UartPort *selected = nullptr;
	unsigned baud = 115200;
	size_t count = 0;
	const UartPort *ports = uart_ports(count);

	if (start) {
		if ((argc != 4 && argc != 6) || (argc == 6 &&
		    (strcmp(argv[4], "--baud") != 0 || !parse_baud(argv[5], baud)))) {
			return reject("INVALID_COMMAND", "Expected uart start <LPUARTn> [--baud <supported rate>].");
		}

		for (size_t i = 0; i < count; ++i) {
			if (strcmp(argv[3], ports[i].name) == 0) { selected = &ports[i]; break; }
		}

		if (!selected) { return reject("INVALID_COMMAND", "Port unavailable for production testing; use prodtest uart list."); }

	} else if ((!stop && !status && !list) || argc != 3) {
		return reject("INVALID_COMMAND", "Expected uart start <LPUARTn> [--baud <rate>], stop, status or list.");
	}

	if (pthread_mutex_trylock(&command_mutex) != 0) { return reject("BUSY", "Another UART control request is active."); }

	struct Unlock {
		~Unlock() { pthread_mutex_unlock(&command_mutex); }
	} unlock;

	// A timed-out stop may have completed since the caller last checked. Only
	// promote to stopped after cleanup AND exit, under command ownership.
	const Session observed = snapshot();

	if (observed.done && observed.phase == Phase::Stopping && !uart_task_running(task) && !observed.cleanup_error) {
		task = -1;
		pthread_mutex_lock(&state_mutex);
		session.phase = Phase::Stopped;
		pthread_mutex_unlock(&state_mutex);
	}

	if (!observed.done && observed.phase == Phase::Running && !uart_task_running(task)) {
		// External task deletion cannot establish restoration/descriptor cleanup.
		pthread_mutex_lock(&state_mutex);
		session.phase = Phase::Error;
		session.cleanup_error = ECHILD;
		pthread_mutex_unlock(&state_mutex);
	}

	if (list) {
		UartReply reply;
		const Session value = snapshot();
		size_t used = snprintf(reply.text, sizeof(reply.text), "Reviewed UART test ports: %u", (unsigned)count);

		for (size_t i = 0; i < count; ++i) {
			const bool active = value.port == &ports[i] && value.phase != Phase::Stopped;
			const int n = snprintf(reply.text + used, sizeof(reply.text) - used, "\n%s %s %s",
					       ports[i].name, ports[i].device, active ? "active" : "stopped");

			if (n < 0 || (size_t)n >= sizeof(reply.text) - used) { return reject("OPERATION_FAILED", "UART list exceeds response capacity."); }

			used += n;
		}

		return reply;
	}

	const Session old = snapshot();

	if (status) { return describe(old.phase == Phase::Error ? "OPERATION_FAILED" : "OK"); }

	if (hrt_absolute_time() >= deadline) { return reject("EXEC_TIMEOUT", "UART control deadline expired before dispatch."); }

	if (start && old.phase == Phase::Running && !old.stop && old.port == selected && old.baud == baud) {
		UartReply reply = describe("OK");
		const size_t used = strlen(reply.text);
		snprintf(reply.text + used, sizeof(reply.text) - used, "\nAlready running");
		return reply; // Idempotent: do not discard data or reset counters.
	}

	if (!stop_session(deadline)) {
		return describe(snapshot().cleanup_error ? "OPERATION_FAILED" : "EXEC_TIMEOUT");
	}

	if (stop) { return describe(hrt_absolute_time() >= deadline ? "EXEC_TIMEOUT" : "OK"); }

	const Session previous = snapshot();

	if (hrt_absolute_time() >= deadline) { return reject("EXEC_TIMEOUT", "Previous UART stopped; deadline expired before new start."); }

	pthread_mutex_lock(&state_mutex);
	session = Session {};
	session.phase = Phase::Starting;
	session.port = selected;
	session.baud = baud;
	session.done = false;
	pthread_mutex_unlock(&state_mutex);
	task = uart_spawn(echo_task);

	if (task < 0) {
		pthread_mutex_lock(&state_mutex);
		session.done = true;
		session.phase = Phase::Error;
		session.io_error = -task;
		pthread_mutex_unlock(&state_mutex);
		return describe("OPERATION_FAILED");
	}

	while (snapshot().phase == Phase::Starting && hrt_absolute_time() < deadline) { usleep(10000); }

	const bool expired = hrt_absolute_time() >= deadline;

	if (snapshot().phase != Phase::Running || expired) {
		stop_session(deadline);
		return describe(expired ? "EXEC_TIMEOUT" : "OPERATION_FAILED");
	}

	UartReply reply = describe("OK");
	const size_t used = strlen(reply.text);
	snprintf(reply.text + used, sizeof(reply.text) - used, "\nPrevious: %s RX=%" PRIu64 " TX=%" PRIu64,
		 previous.port ? previous.port->name : "none", previous.rx, previous.tx);
	return reply;
}
}
