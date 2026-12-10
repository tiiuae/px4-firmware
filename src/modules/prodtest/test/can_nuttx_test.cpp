// Run the actual NuttX adapter, replacing only OS/driver calls.
#include "../can_platform.hpp"
#include <can.h>
#include <px4_platform_common/tasks.h>
#include <net/if.h>
#include <nuttx/can.h>
#include <nuttx/net/ioctl.h>
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <string.h>
#include <sys/socket.h>
#include <vector>

static int next_fd, sockets, closes, ups, fail_bind, fail_up;
static bool driver_up[2], bad_health, fail_send, fail_close, bad_timing, bad_hardware;
extern "C" int board_can_check(unsigned int port)
{
	assert(port == 1 || port == 3);
	return bad_hardware ? -EIO : 0;
}
static int entry(int, char **) { return 0; }
int px4_task_spawn_cmd(const char *name, int, int, int stack, px4_main_t main, char *const argv[])
{
	assert(strcmp(name, "pt_can_echo") == 0 && stack == 2400 && main == entry && argv == nullptr);
	return 123;
}
extern "C" int __wrap_kill(pid_t, int) { return 0; }
extern "C" int __wrap_socket(int domain, int type, int protocol)
{
	assert(domain == PF_CAN && type == SOCK_RAW && protocol == CAN_RAW);
	++sockets; return next_fd++;
}
extern "C" int __wrap_close(int)
{
	++closes;
	if (fail_close) { errno = EIO; return -1; }
	return 0;
}
extern "C" int __wrap_fcntl(int, int op, ...)
{
	assert(op == F_GETFL || op == F_SETFL); return 0;
}
extern "C" int __wrap_ioctl(int, unsigned long op, ...)
{
	va_list args; va_start(args, op);
	ifreq *request = (ifreq *)va_arg(args, unsigned long); va_end(args);
	assert(strcmp(request->ifr_name, "can0") == 0 || strcmp(request->ifr_name, "can1") == 0);
	const unsigned slot = strcmp(request->ifr_name, "can0") ? 1 : 0;
	if (op == SIOCGIFFLAGS) { request->ifr_flags = driver_up[slot] ? IFF_UP : 0; }
	else if (op == SIOCGIFINDEX) { request->ifr_ifindex = strcmp(request->ifr_name, "can0") ? 5 : 4; }
	else if (op == SIOCGCANBITRATE) {
		request->ifr_ifru.ifru_can_data = {};
		request->ifr_ifru.ifru_can_data.arbi_bitrate = bad_timing ? 500000 : 1000000;
		request->ifr_ifru.ifru_can_data.arbi_samplep = 80;
	} else if (op == SIOCSIFFLAGS) {
		// Any interface-down request or repeated hardware activation is a bug.
		assert(request->ifr_flags == IFF_UP && !driver_up[slot]);
		++ups;
		if (ups == fail_up) { errno = EIO; return -1; }
		driver_up[slot] = true;
	} else if (op == SIOCGCANERRORS) {
		request->ifr_ifru.ifru_can_errors = {};
		request->ifr_ifru.ifru_can_errors.errors = bad_health ? 1 : 0;
	} else { assert(false); }
	return 0;
}
extern "C" int __wrap_setsockopt(int, int level, int option, const void *value, socklen_t length)
{
	assert(level == SOL_CAN_RAW);
	if (option == CAN_RAW_LOOPBACK) { assert(length == sizeof(int) && *(const int *)value == 0); }
	else {
		assert(option == CAN_RAW_FILTER && length == sizeof(can_filter));
		const auto *filter = (const can_filter *)value;
		assert(filter->can_id == 0x600);
		assert(filter->can_mask == (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG | CAN_SFF_MASK));
	}
	return 0;
}
extern "C" int __wrap_bind(int, const sockaddr *address, socklen_t size)
{
	const auto *can = (const sockaddr_can *)address;
	assert(size == sizeof(*can) && can->can_family == AF_CAN);
	assert(can->can_ifindex == 4 || can->can_ifindex == 5);
	if (fail_bind == sockets) { errno = EIO; return -1; }
	return 0;
}
extern "C" ssize_t __wrap_recv(int, void *data, size_t size, int flags)
{
	assert(size == sizeof(can_frame) && flags == MSG_DONTWAIT);
	auto *frame = (can_frame *)data;
	*frame = {};
	frame->can_id = 0x600; frame->can_dlc = 1; frame->data[0] = 0xff;
	return sizeof(*frame);
}
extern "C" ssize_t __wrap_send(int, const void *data, size_t size, int flags)
{
	assert(size == sizeof(can_frame) && flags == MSG_DONTWAIT);
	const auto *frame = (const can_frame *)data;
	assert(frame->can_id == 0x601 && frame->can_dlc == 1 && frame->data[0] == 0xff);
	if (fail_send) { errno = EAGAIN; return -1; }
	return size;
}
int main(int argc, char **argv)
{
	assert(prodtest::can_spawn(entry) == 123);
	assert(prodtest::can_detach_stdio() == 0 && closes == 3);
	closes = 0;
	if (argc > 1) {
		const char *failure = argv[1];
		if (!strcmp(failure, "busy")) {
			driver_up[0] = true;
			assert(prodtest::can_open(1000000) == -EBUSY);
			assert(prodtest::can_close() == 0 && ups == 0 && driver_up[0]);
		} else if (!strcmp(failure, "timing")) {
			bad_timing = true;
			assert(prodtest::can_open(1000000) == -EINVAL);
			assert(prodtest::can_close() == 0 && ups == 0);
		} else if (!strcmp(failure, "partial")) {
			fail_bind = 2;
			assert(prodtest::can_open(1000000) == -EIO);
			assert(prodtest::can_close() == 0 && ups == 1 && closes == 2);
			fail_bind = 0;
			assert(prodtest::can_open(1000000) == 0 && ups == 2);
			assert(prodtest::can_close() == 0);
		} else if (!strcmp(failure, "activation") || !strcmp(failure, "hardware")) {
			fail_up = !strcmp(failure, "activation") ? 2 : 0;
			bad_hardware = !strcmp(failure, "hardware");
			assert(prodtest::can_open(1000000) == -EIO);
			assert(prodtest::can_close() == 0);
			const int before = sockets;
			assert(prodtest::can_open(1000000) == -EIO && sockets == before);
		} else {
			assert(!strcmp(failure, "close"));
			assert(prodtest::can_open(1000000) == 0);
			fail_close = true;
			assert(prodtest::can_close() == -EIO && closes == 2 && ups == 2);
			fail_close = false;
			assert(prodtest::can_close() == 0 && closes == 4 && ups == 2);
		}
		return 0;
	}
	assert(prodtest::can_open(500000) == -EINVAL && sockets == 0);
	// fd 0 is valid after detaching inherited stdio.
	assert(prodtest::can_open(1000000) == 0 && ups == 2 && sockets == 2);
	prodtest::CanFrame frame {};
	assert(prodtest::can_receive(0, frame) == 1 && frame.length == 1 && frame.data[0] == 0xff);
	frame.id = 0x601;
	assert(prodtest::can_send(0, frame) == 0);
	fail_send = true;
	assert(prodtest::can_send(0, frame) == -EAGAIN);
	bad_health = true;
	assert(prodtest::can_receive(1, frame) == -EIO);
	assert(prodtest::can_close() == 0 && closes == 2 && ups == 2);
	assert(driver_up[0] && driver_up[1]);
	bad_health = false;
	assert(prodtest::can_open(1000000) == 0 && ups == 2); // Reuse without resets.
	assert(prodtest::can_close() == 0 && closes == 4 && ups == 2);
}
