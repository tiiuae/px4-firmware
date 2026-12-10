/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "can.hpp"
#include "can_platform.hpp"

#include <drivers/drv_hrt.h>
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

namespace prodtest
{
namespace
{
constexpr uint64_t ControlBudget = 3000000;
constexpr uint64_t WriteBudget = 1000000;
struct Session {
	bool running{false};
	bool stop{false};
	bool done{true};
	uint64_t rx[2] {};
	uint64_t tx[2] {};
	int error{0};
	int cleanup{0};
};
Session session;
int task = -1;
pthread_mutex_t command_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;

/** Copy worker state without holding its mutex across I/O or waits. */
Session snapshot()
{
	pthread_mutex_lock(&state_mutex);
	const Session value = session;
	pthread_mutex_unlock(&state_mutex);
	return value;
}

/** Construct a bounded control error without touching the service. */
CanReply reject(const char *status, const char *text)
{
	CanReply reply;
	reply.status = status;
	snprintf(reply.text, sizeof(reply.text), "%s", text);
	return reply;
}

/** Describe retained counts; TX counts indicate socket acceptance only. */
CanReply describe(const char *status)
{
	const Session value = snapshot();
	const char *phase = value.error || value.cleanup ? "error" :
			    (value.running && !value.stop ? "READY" : (value.done ? "stopped" : "stopping"));
	CanReply reply;
	reply.status = status;
	snprintf(reply.text, sizeof(reply.text),
		 "CAN echo: %s\nCAN mode: Classical\nBitrate: 1000000 bit/s\nCAN1 RX: %" PRIu64 " TX: %" PRIu64
		 "\nCAN3 RX: %" PRIu64 " TX: %" PRIu64 "\nI/O errno: %d\nCleanup errno: %d"
		 "\nStop leaves activated controllers running.",
		 phase,
		 value.rx[0], value.tx[0], value.rx[1], value.tx[1], value.error, value.cleanup);
	return reply;
}

/**
 * Background CAN echo worker entry point, launched by can_spawn() when
 * can_request() handles start. Runs independently of the command/control task
 * and owns both echo sockets until stop/error. Detaches inherited stdio so
 * echo survives control-shell disconnect.
 *
 * The worker calls can_receive() for requests on each port and can_send() for
 * responses with unchanged payloads and port-specific response identifiers.
 *
 * Each channel has one pending response, so a stalled CAN1 TX does not prevent
 * CAN3 reception. Only standard data frames with request ID 0x600 are echoed;
 * RTR, extended/error frames, wrong IDs and invalid lengths are ignored.
 * Pending writes have a one-second budget. No busy loop or unbounded queue is
 * used. Any failure closes both ports; errors are retained for stop to report.
 */
int echo_task(int, char **)
{
	int error = -can_detach_stdio();
	bool opened = false;

	if (!error) {
		opened = true; // close also unwinds partially successful can_open().
		error = -can_open(1000000);
	}

	pthread_mutex_lock(&state_mutex);
	session.running = !error && !session.stop;
	pthread_mutex_unlock(&state_mutex);
	CanFrame pending[2] {};
	bool queued[2] {};
	uint64_t since[2] {};

	while (!error && !snapshot().stop) {
		for (unsigned slot = 0; slot < 2 && !error; ++slot) {
			if (!queued[slot]) {
				CanFrame frame {};
				const int received = can_receive(slot, frame);

				if (received < 0 && received != -EAGAIN && received != -EINTR) { error = -received; break; }

				if (received == 1 && frame.id == 0x600 && frame.length <= 8) {
					pending[slot] = frame;
					pending[slot].id = slot == 0 ? 0x601 : 0x603;
					queued[slot] = true;
					since[slot] = hrt_absolute_time();
					pthread_mutex_lock(&state_mutex);
					++session.rx[slot];
					pthread_mutex_unlock(&state_mutex);
				}
			}

			if (queued[slot]) {
				const int sent = can_send(slot, pending[slot]);

				if (sent == 0) {
					queued[slot] = false;
					pthread_mutex_lock(&state_mutex);
					++session.tx[slot];
					pthread_mutex_unlock(&state_mutex);

				} else if (sent != -EAGAIN && sent != -EINTR) { error = -sent; }
				else if (hrt_absolute_time() - since[slot] >= WriteBudget) { error = ETIMEDOUT; }
			}
		}

		usleep(1000);
	}

	const int cleanup = opened ? -can_close() : 0;
	pthread_mutex_lock(&state_mutex);
	session.error = error;
	session.cleanup = cleanup;
	session.running = false;
	session.done = true;
	pthread_mutex_unlock(&state_mutex);
	return 0;
}

/**
 * Cooperatively stop, then confirm cleanup AND task exit before replacement.
 * Requires command_mutex. A timeout preserves state; no task is forcibly killed.
 */
bool stop_session(uint64_t deadline)
{
	pthread_mutex_lock(&state_mutex);
	session.stop = true;
	pthread_mutex_unlock(&state_mutex);

	while (!snapshot().done || can_task_running(task)) {
		if (hrt_absolute_time() >= deadline) { return false; }

		usleep(1000);
	}

	if (snapshot().cleanup) { return false; }

	task = -1;
	return true;
}
}

/**
 * Handle CAN start or stop after command-protocol metadata is removed.
 *
 * Validate arguments before changing the service and serialize control calls
 * with command_mutex; concurrent calls return BUSY. Repeating an active start
 * preserves the worker and counters. Stop cooperatively requests worker exit
 * and confirms socket cleanup and task termination, leaving activated CAN
 * controllers running. Cleanup failures prevent replacement until reboot.
 *
 * Control waits use the earlier of the supplied deadline and a local three-
 * second budget. A timeout can leave startup or shutdown pending; it does not
 * forcibly terminate the worker or preempt a blocking platform call. The
 * deadline does not limit the lifetime of a successfully started echo service.
 *
 * @param argc Argument count after protocol metadata removal.
 * @param argv Command strings starting with prodtest can; not retained.
 * @param deadline Absolute hrt deadline in microseconds, or zero to use only
 *                 the local control budget.
 * @return Manual/protocol status and service counts/errors; no host test verdict.
 */
CanReply can_request(int argc, char *argv[], uint64_t deadline)
{
	if (argc != 3) { return reject("INVALID_COMMAND", "Expected can start or can stop."); }

	const bool start = strcmp(argv[2], "start") == 0;
	const bool stop = strcmp(argv[2], "stop") == 0;
	if (!start && !stop) {
		return reject("INVALID_COMMAND", "Expected can start (Classical CAN 1000000 bit/s), or can stop.");
	}

	const uint64_t local = hrt_absolute_time() + ControlBudget;
	if (!deadline || deadline > local) { deadline = local; }

	if (pthread_mutex_trylock(&command_mutex)) { return reject("BUSY", "Another CAN control request is active."); }

	struct Unlock { ~Unlock() { pthread_mutex_unlock(&command_mutex); } } unlock;
	const Session old = snapshot();

	if (!old.done && !can_task_running(task)) {
		pthread_mutex_lock(&state_mutex);
		session.cleanup = ECHILD;
		pthread_mutex_unlock(&state_mutex);
		return describe("OPERATION_FAILED");
	}

	if (hrt_absolute_time() >= deadline) { return reject("EXEC_TIMEOUT", "CAN control deadline expired before dispatch."); }

	if (start && old.running && !old.stop) { return describe("OK"); }

	if (!stop_session(deadline)) { return describe(snapshot().cleanup ? "OPERATION_FAILED" : "EXEC_TIMEOUT"); }

	if (stop) {
		return describe(hrt_absolute_time() >= deadline ? "EXEC_TIMEOUT" :
				(snapshot().error ? "OPERATION_FAILED" : "OK"));
	}

	if (hrt_absolute_time() >= deadline) { return reject("EXEC_TIMEOUT", "CAN stopped; deadline expired before new start."); }

	pthread_mutex_lock(&state_mutex);
	session = Session {};
	session.done = false;
	pthread_mutex_unlock(&state_mutex);
	task = can_spawn(echo_task);

	if (task < 0) {
		pthread_mutex_lock(&state_mutex);
		session.error = -task;
		session.done = true;
		pthread_mutex_unlock(&state_mutex);
		return describe("OPERATION_FAILED");
	}

	while (!snapshot().running && !snapshot().done) {
		if (hrt_absolute_time() >= deadline) {
			pthread_mutex_lock(&state_mutex);
			session.stop = true;
			pthread_mutex_unlock(&state_mutex);
			return describe("EXEC_TIMEOUT");
		}

		usleep(1000);
	}

	const Session ready = snapshot();
	if (hrt_absolute_time() >= deadline) {
		pthread_mutex_lock(&state_mutex);
		session.stop = true;
		pthread_mutex_unlock(&state_mutex);
		return describe("EXEC_TIMEOUT");
	}
	return describe(ready.running && !ready.stop ? "OK" : "OPERATION_FAILED");
}
}
