/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "uart.hpp"
#include <px4_platform_common/px4_config.h>

#if defined(PRODTEST_UART_EVK) && defined(__PX4_NUTTX)
# if !defined(CONFIG_IMXRT_LPUART1) || !defined(CONFIG_LPUART12_SERIAL_CONSOLE)
#  error "EVK UART test mapping requires LPUART1 and the LPUART12 console"
# endif
# if defined(CONFIG_LPUART1_IFLOWCONTROL) || defined(CONFIG_LPUART1_OFLOWCONTROL) || defined(CONFIG_SYSLOG_CHAR)
#  error "Review EVK UART test ownership before enabling UART flow control or character-device syslog"
# endif
#endif

namespace prodtest
{
const UartPort *uart_ports(size_t &count)
{
#if defined(PRODTEST_UART_EVK)
	// EVK MCU-Link primary VCOM, confirmed independently of the LPUART12 console.
	// LPUART3 conflicts with SD power; never expose it merely because it is enabled.
	static const UartPort ports[] {{"LPUART1", "/dev/ttyS1"}};
	count = sizeof(ports) / sizeof(ports[0]);
	return ports;
#else
	// Final Salukini mappings are deliberately unavailable until hardware review.
	count = 0;
	return nullptr;
#endif
}
}
