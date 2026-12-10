/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
/**
 * @file can_nuttx.cpp
 * NuttX task and raw CAN socket backend for the EVK echo service.
 *
 * can.cpp owns command handling and echo logic; the original NuttX FlexCAN
 * driver owns hardware transfers. Board registration maps can0 to physical
 * CAN1 and can1 to CAN3. The worker owns the sockets; activation state persists
 * across worker restarts until reboot. Platform I/O and cleanup functions must
 * run in the worker's descriptor group, not in the command task.
 */
#include "can_platform.hpp"
#include <can.h>

#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <nuttx/can.h>
#include <nuttx/net/ioctl.h>
#include <signal.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <px4_platform_common/tasks.h>

namespace prodtest
{
namespace
{
const char *const Interfaces[2] {"can0", "can1"}; // Board registers CAN1, then CAN3.
int sockets[2] {-1, -1};
// Exclusive service use: only the worker accesses this state, and command
// handling confirms its exit before launching a replacement worker.
bool activated[2] {};
bool activation_failed = false;
}

/**
 * Launch an independent pt_can_echo task with a 2400-byte stack.
 * Its own descriptor group lets echo survive command return/shell disconnect;
 * the entry function must detach inherited stdio before opening CAN sockets.
 * @param entry Worker entry point; no command arguments are supplied.
 * @return Task ID on success, or negative errno on launch failure.
 */
int can_spawn(int (*entry)(int, char **))
{
	const int task = px4_task_spawn_cmd("pt_can_echo", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 2400, entry, nullptr);
	return task < 0 ? -(errno ? errno : EIO) : task;
}

/**
 * Probe task existence with signal zero, without terminating or signaling work.
 * Errors other than ESRCH conservatively count as a surviving task, preventing
 * replacement while termination is uncertain.
 * @param task Task ID returned by can_spawn(), or a negative inactive marker.
 * @return True if the task exists or its absence cannot be confirmed.
 */
bool can_task_running(int task)
{
	return task >= 0 && (kill(task, 0) == 0 || errno != ESRCH);
}

/**
 * Release the worker's inherited stdin/stdout/stderr so it retains no shell link.
 * The board clones only stdio into new tasks. Call inside the new worker before
 * opening CAN sockets, which may reuse descriptors 0..2; never call in the
 * control task. All three closes are attempted; already closed fds are accepted.
 * @return Zero on success, or the first negative errno other than EBADF.
 */
int can_detach_stdio()
{
	int error = 0;
	for (int fd = 0; fd < 3; ++fd) {
		if (close(fd) < 0 && errno != EBADF && !error) { error = -errno; }
	}
	return error;
}

/**
 * Open filtered, nonblocking echo sockets on both EVK CAN interfaces.
 *
 * Worker-only, after stdio detachment and before receive/send. Previous sockets
 * must have been successfully closed. Check interface flags against persistent
 * activation state to reject unexpected state/ownership. Read, rather than
 * change, driver timing: require Classical CAN at 1 Mbit/s and 80% sample point.
 * Disable local socket loopback, accept only standard data request ID 0x600,
 * and bind each socket to its corresponding interface.
 *
 * First use activates each interface once; later sessions reuse it without
 * driver reset/reconfiguration. board_can_check() verifies hardware readiness.
 * An attempted activation or readiness check failure latches a failure until
 * reboot. Other startup failures may leave one interface activated and/or
 * sockets partially acquired; the caller must always run can_close() on failure.
 * Hardware activation is not rolled back by cleanup.
 *
 * @param bitrate Nominal bitrate in bit/s; only 1000000 is accepted.
 * @return Zero when both sockets/interfaces are ready, otherwise negative errno.
 */
int can_open(unsigned bitrate)
{
	if (bitrate != 1000000) { return -EINVAL; }
	if (activation_failed) { return -EIO; } // Never retry a partial hardware activation.
	for (unsigned slot = 0; slot < 2; ++slot) {
		const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
		if (fd < 0) { return -errno; }
		sockets[slot] = fd;
		struct ifreq request {};
		strncpy(request.ifr_name, Interfaces[slot], IFNAMSIZ - 1);
		if (ioctl(fd, SIOCGIFFLAGS, (unsigned long)&request) < 0) { return -errno; }
		if (bool(request.ifr_flags & IFF_UP) != activated[slot]) { return -EBUSY; }
		request.ifr_ifru.ifru_can_data = {};
		if (ioctl(fd, SIOCGCANBITRATE, (unsigned long)&request) < 0) { return -errno; }
		const auto &timing = request.ifr_ifru.ifru_can_data;
		if (timing.arbi_bitrate != bitrate || timing.arbi_samplep != 80 || timing.data_bitrate) { return -EINVAL; }
		if (ioctl(fd, SIOCGIFINDEX, (unsigned long)&request) < 0) { return -errno; }
		struct sockaddr_can address {};
		address.can_family = AF_CAN;
		address.can_ifindex = request.ifr_ifindex;
		int off = 0;
		if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_LOOPBACK, &off, sizeof(off)) < 0) { return -errno; }
		struct can_filter filter {};
		filter.can_id = 0x600;
		filter.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG | CAN_SFF_MASK;
		if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) { return -errno; }
		if (bind(fd, (struct sockaddr *)&address, sizeof(address)) < 0) { return -errno; }
		const int flags = fcntl(fd, F_GETFL);
		if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) { return -errno; }
		if (!activated[slot]) {
			// The original driver's shutdown/reconfiguration paths are avoided.
			// Latch an attempted activation until all hardware checks pass.
			activation_failed = true;
			request.ifr_flags = IFF_UP;
			if (ioctl(fd, SIOCSIFFLAGS, (unsigned long)&request) < 0) { return -errno; }
			activated[slot] = true;
		}
		const int result = board_can_check(slot == 0 ? 1 : 3);
		if (result < 0) { activation_failed = true; return result; }
		activation_failed = false;
	}
	return 0;
}

/**
 * Check controller health and attempt to receive one frame without blocking.
 * Fail on non-active controller state, recorded bus errors or receive overruns,
 * even when no frame reaches the socket. Validate frame size and Classical CAN
 * payload length before converting to the application's CanFrame representation.
 * Recorded driver errors are not cleared here and may require reboot to clear.
 * @param slot Logical port: 0 for CAN1, 1 for CAN3; its socket must be open.
 * @param frame Receives ID/flags, length and payload only on a successful read.
 * @return 1 for a frame, 0 when none is available, or negative errno on failure.
 */
int can_receive(unsigned slot, CanFrame &frame)
{
	struct ifreq errors {};
	strncpy(errors.ifr_name, Interfaces[slot], IFNAMSIZ - 1);
	if (ioctl(sockets[slot], SIOCGCANERRORS, (unsigned long)&errors) < 0) { return -errno; }
	const auto &health = errors.ifr_ifru.ifru_can_errors;
	if (health.state != CAN_ERRSTATE_ACTIVE || health.errors || health.rx_overruns) { return -EIO; }
	struct can_frame input {};
	const ssize_t received = recv(sockets[slot], &input, sizeof(input), MSG_DONTWAIT);
	if (received < 0) { return errno == EAGAIN ? 0 : -errno; }
	if (received != sizeof(input) || input.can_dlc > 8) { return -EPROTO; }
	frame.id = input.can_id;
	frame.length = input.can_dlc;
	memcpy(frame.data, input.data, frame.length);
	return 1;
}

/**
 * Convert and submit one response through the selected nonblocking CAN socket.
 * Socket acceptance does not prove bus delivery; the host checks the returned
 * frame and payload. The caller handles transient send errors and TX deadlines.
 * @param slot Logical port: 0 for CAN1, 1 for CAN3; its socket must be open.
 * @param frame Valid Classical CAN frame with payload length at most eight bytes.
 * @return Zero for full socket acceptance, or negative errno on failure; a short
 *         write is reported as -EIO.
 */
int can_send(unsigned slot, const CanFrame &frame)
{
	struct can_frame output {};
	output.can_id = frame.id;
	output.can_dlc = frame.length;
	memcpy(output.data, frame.data, frame.length);
	const ssize_t sent = send(sockets[slot], &output, sizeof(output), MSG_DONTWAIT);
	return sent < 0 ? -errno : (sent == sizeof(output) ? 0 : -EIO);
}

/**
 * Close both worker-owned echo sockets, including partial startup acquisitions.
 * Attempt both closes even if one fails. Successfully closed slots become -1;
 * a failed close retains its descriptor so cleanup failure is not hidden.
 * No interface-down, reset or queue-flush operation is issued. Persistent
 * activation/failure state is retained until reboot; activated controllers may
 * still ACK traffic, and already queued transmissions may finish after stop.
 *
 * DESIGN DECISION: Interfaces remain up because the original driver's stop path does not
 * cancel pending work/watchdogs or propagate reset failures. Avoiding that
 * path is a precaution; reliable down/up reconfiguration is not yet validated.
 * @return Zero if all sockets are closed, or the first negative close errno.
 */
int can_close()
{
	int error = 0;
	for (unsigned slot = 0; slot < 2; ++slot) {
		if (sockets[slot] < 0) { continue; }
		if (close(sockets[slot]) < 0) {
			if (!error) { error = -errno; }
		} else { sockets[slot] = -1; }
	}
	return error;
}
}
