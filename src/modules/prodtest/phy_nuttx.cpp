/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "phy_platform.hpp"
#include <drivers/drv_hrt.h>
#include <errno.h>
#include <nuttx/config.h>
#if !defined(CONFIG_IMXRT_NETC_PRODTEST)
#error "PHY diagnostics require the isolated production patch: build with make <board>_prodtest or px4build"
#endif
#include <nuttx/net/netc_prodtest.h>

namespace prodtest
{
/**
 * Claim/isolate the board-selected attachment through the production NETC driver.
 * @param port Reviewed controller and switch-port binding; NETC resolves its PHY address.
 * @param session Receives the driver token on success; initially unowned.
 * @param deadline Absolute HRT deadline in microseconds, including caller-reserved cleanup.
 * @return Zero with ownership, or negative errno; expired/sub-ms budgets do not call the driver.
 * Lease milliseconds are rounded down and capped at ten seconds; no cleanup time
 * is added. Caller serializes requests and must end every successfully claimed lease.
 */
int phy_begin(const PhyPort &port, PhySession &session, uint64_t deadline)
{
	const uint64_t now = hrt_absolute_time();
	if (now >= deadline) { return -ETIMEDOUT; }
	const uint64_t remaining = deadline - now;
	const uint32_t ms = uint32_t((remaining < 10000000 ? remaining : 10000000) / 1000);
	if (!ms) { return -ETIMEDOUT; }
	return imxrt_netc_prodtest_begin(port.controller, port.port, ms, &session.token);
}
/**
 * Read the selected PHY page through a driver-validated lease.
 * @param session Owned driver token; the driver validates owner and expiry.
 * @param reg Clause-22 register number, 0..31.
 * @param value Receives the register contents on success.
 * @return Zero on success, otherwise negative errno; no page change is performed.
 */
int phy_read(PhySession &session, unsigned reg, uint16_t &value)
{
	return imxrt_netc_prodtest_read(session.token, reg, &value);
}
/**
 * Write a Clause-22 register through the driver's restoration journal.
 * @param session Owned driver token; the driver validates owner and expiry.
 * @param reg Register number, 0..31; register 31 selects the PHY page.
 * @param value New register contents.
 * @return Zero on success or negative errno, including EBUSY after MAC activation.
 * The driver saves original register state before mutation for lease cleanup.
 */
int phy_write(PhySession &session, unsigned reg, uint16_t value)
{
	return imxrt_netc_prodtest_write(session.token, reg, value);
}
/**
 * Submit one frame to NETC DMA and wait for its receive frame without comparing bytes.
 * @param session Owned lease with PHY loopback/readiness already established.
 * @param tx Input frame buffer, borrowed until this synchronous call returns.
 * @param rx Output buffer with capacity for length bytes.
 * @param length Ethernet header plus payload size in bytes, excluding FCS; 60..1514.
 * @param received Receives the actual driver-reported size; unchanged if the deadline already expired.
 * @param deadline Absolute HRT receive deadline in microseconds, at most 100 ms away.
 * @return Zero on exchange, negative errno on failure; an expired deadline skips DMA.
 * Remaining time rounds up to milliseconds. The driver locks each access, starts
 * the MAC on first exchange, and reports MAC errors even without a received frame.
 */
int phy_exchange(PhySession &session, const uint8_t *tx, uint8_t *rx,
		 size_t length, size_t &received, uint64_t deadline)
{
	const uint64_t now = hrt_absolute_time();
	if (now >= deadline) { return -ETIMEDOUT; }
	const uint64_t remaining = deadline - now;
	unsigned actual = 0;
	const int rc = imxrt_netc_prodtest_exchange(session.token, tx, rx, length,
						 &actual, uint32_t((remaining + 999) / 1000));
	received = actual;
	return rc;
}
/**
 * Complete driver restoration and invalidate the caller's token on every return.
 * @param session Lease to release, including a failed or expired test's lease.
 * @param clean True only after a complete passing corpus; residual RX then fails cleanup.
 * @return Zero for verified restoration, otherwise negative errno requiring reboot.
 * Driver cleanup stops the MAC before restoring PHY state and quarantines an
 * uncertain network path. This adapter does not cancel cleanup at an HRT deadline.
 */
int phy_end(PhySession &session, bool clean)
{
	const int rc = imxrt_netc_prodtest_end(session.token, clean);
	session.token = 0;
	return rc;
}
}
