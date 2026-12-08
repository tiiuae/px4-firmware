#include "../uart.hpp"
#include <assert.h>
#include <string.h>
int main()
{
	size_t count = 99;
	const auto *ports = prodtest::uart_ports(count);
#if defined(PRODTEST_UART_EVK)
	assert(count == 1 && ports);
	assert(strcmp(ports[0].name, "LPUART1") == 0);
	assert(strcmp(ports[0].device, "/dev/ttyS1") == 0);
#else
	assert(count == 0 && ports == nullptr);
#endif
}
