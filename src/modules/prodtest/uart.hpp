/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace prodtest
{
struct UartPort {
	const char *name;
	const char *device;
};

struct UartReply {
	const char *status{"OK"};
	char text[320] {};
};

/**
 * Return the board's reviewed production-test ports, excluding debug/shared pins.
 *
 * @param count Receives the number of entries.
 * @return Static table, or nullptr when no ports have been reviewed.
 *
 * Names identify hardware LPUART instances independently of ttyS numbering.
 * The table has static lifetime; nullptr with count zero means no reviewed ports.
 * Adding a port requires checking pin ownership, clocks, driver configuration and
 * competing services. The echo engine supports sequential testing of any entry.
 */
const UartPort *uart_ports(size_t &count);

/**
 * Execute start <LPUARTn> [--baud <rate>], stop, status or list.
 *
 * @param argc Complete prodtest argument count, excluding protocol metadata.
 * @param argv Complete argument array, beginning with prodtest uart.
 * @param deadline Absolute hrt deadline in microseconds, or zero for the default
 *                 two-second control budget. The worker's lifetime is independent.
 * @return Bounded manual/protocol response. OK start means echo is ready, not a
 *         UART acceptance verdict. OK stop requires task exit and descriptor
 *         cleanup. Failures never forcibly delete a task or conceal cleanup errors.
 *
 * Commands reject concurrent UART requests. One task owns its descriptor/settings;
 * starting another reviewed port first stops the old one. Invalid arguments leave
 * the current session unchanged. Echo survives shell disconnects until stop/switch
 * or reboot. Unrelated applications must not open the selected UART during a test.
 */
UartReply uart_request(int argc, char *argv[], uint64_t deadline = 0);
}
