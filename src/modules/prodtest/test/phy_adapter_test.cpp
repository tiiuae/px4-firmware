// Compile the actual NuttX adapter against its patched public header.
#include "../phy_platform.hpp"
#include <nuttx/net/netc_prodtest.h>
#include <assert.h>
#include <errno.h>
static uint64_t now = 100;
static unsigned lease, wait_ms, called;
uint64_t hrt_absolute_time() { return now; }
extern "C" int imxrt_netc_prodtest_begin(unsigned controller, unsigned port,
		unsigned duration, uint32_t *token)
{
	assert(controller == 1 && port == 3);
	lease = duration; *token = 17; ++called; return 0;
}
extern "C" int imxrt_netc_prodtest_read(uint32_t token, unsigned reg, uint16_t *value)
{
	assert(token == 17 && reg == 2); *value = 0x001c; return 0;
}
extern "C" int imxrt_netc_prodtest_write(uint32_t token, unsigned reg, uint16_t value)
{
	assert(token == 17 && reg == 31 && value == 0); return -EIO;
}
extern "C" int imxrt_netc_prodtest_exchange(uint32_t token, const uint8_t *, uint8_t *,
		unsigned length, unsigned *received, unsigned timeout)
{
	assert(token == 17 && length == 60); wait_ms = timeout; *received = 60; return 0;
}
extern "C" int imxrt_netc_prodtest_end(uint32_t token, bool clean)
{
	assert(token == 17 && !clean); return -EIO;
}
int main()
{
	prodtest::PhySession session;
	const prodtest::PhyPort port {"ETH3", prodtest::PhyModel::Rtl8211f, 1, 3};
	assert(prodtest::phy_begin(port, session, now) == -ETIMEDOUT && !called);
	assert(prodtest::phy_begin(port, session, now + 999) == -ETIMEDOUT && !called);
	assert(prodtest::phy_begin(port, session, now + 10000000) == 0 && lease == 10000);
	assert(prodtest::phy_begin(port, session, now + 20000000) == 0 && lease == 10000);
	assert(prodtest::phy_begin(port, session, now + 1500000) == 0 && lease == 1500);
	uint16_t value = 0;
	assert(prodtest::phy_read(session, 2, value) == 0 && value == 0x001c);
	assert(prodtest::phy_write(session, 31, 0) == -EIO);
	uint8_t tx[60] {}, rx[60] {}; size_t received = 0;
	assert(prodtest::phy_exchange(session, tx, rx, 60, received, now) == -ETIMEDOUT);
	assert(prodtest::phy_exchange(session, tx, rx, 60, received, now + 100000) == 0 && received == 60 && wait_ms == 100);
	assert(prodtest::phy_end(session, false) == -EIO && session.token == 0);
}
