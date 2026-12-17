/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "phy_platform.hpp"
#include <drivers/drv_hrt.h>
#include <errno.h>
#include <unistd.h>

namespace prodtest
{
/**
 * Validate RTL8211F/FD standard silicon, then select PCS loopback at 1000/full.
 * @param session Owned NETC lease; caller must end it even when setup fails.
 * @param identity Receives ID1:ID2 after both successful reads.
 * @param stage Receives the attempted stage or specific rejected PHY state.
 * @param deadline Absolute HRT deadline in us, bounding setup/readiness.
 * @return Zero after BMCR readback and readiness, or negative errno; caller ends session.
 * Match NXP PHY_RTL8211F_EnableLoopback: BMCR=4140, no AN restart on entry.
 * Like Linux genphy_loopback, poll BMSR link at 5 ms intervals for up to 500 ms.
 * MDIO calls release the network lock before sleeping; no register lock is held.
 * Changed registers are journaled/restored. No reset or RGMII delay writes.
 * Reject the -VD variant: its delay configuration and identity differ.
 */
int phy_rtl8211f_enter(PhySession &session, uint32_t &identity, const char *&stage, uint64_t deadline)
{
	stage = "identity";
	uint16_t id1 = 0, id2 = 0, control = 0;
	int rc = phy_write(session, 31, 0);
	if (!rc) { rc = phy_read(session, 2, id1); }
	if (!rc) { rc = phy_read(session, 3, id2); }
	if (rc) { return rc; }
	identity = uint32_t(id1) << 16 | id2;
	if (id1 != 0x001c || (id2 & 0xfff0) != 0xc910) { return -ENODEV; }
	uint16_t link = 0;
	stage = "link-check";
	rc = phy_read(session, 1, link);
	if (!rc) { rc = phy_read(session, 1, link); } // BMSR link is latched low.
	if (rc) { return rc; }
	if (link & 4) { stage = "cable-connected"; return -EBUSY; }
	stage = "control-check";
	rc = phy_read(session, 0, control);
	if (rc) { return rc; }
	if (control & 0xcc00) {
		stage = control & 0x8000 ? "PHY-reset" : control & 0x4000 ? "PHY-loopback-active" :
			control & 0x0800 ? "PHY-power-down" : "PHY-isolated";
		return -EBUSY;
	}
	// Datasheet 8.3.16: keep RGMII clocks awake without changing strapped delays.
	uint16_t power = 0;
	stage = "power-setup";
	rc = phy_write(session, 31, 0x0a43);
	if (!rc) { rc = phy_read(session, 24, power); }
	if (!rc) { rc = phy_write(session, 24, power & ~uint16_t(4)); }
	if (!rc) { rc = phy_write(session, 31, 0); }
	if (rc) { return rc; }
	// NXP's RTL8211F sequence sets loopback/speed/duplex without restarting AN.
	control = 0x4140;
	stage = "loopback-setup";
	rc = phy_write(session, 0, control);
	uint16_t actual = 0;
	if (!rc) { rc = phy_read(session, 0, actual); }
	if (!rc && (actual & 0x7d60) != 0x4140) { rc = -EIO; }
	if (rc) { return rc; }
	stage = "loopback-ready";
	const uint64_t started = hrt_absolute_time();
	const uint64_t ready_deadline = started + 500000 < deadline ? started + 500000 : deadline;
	while (hrt_absolute_time() < ready_deadline) {
		rc = phy_read(session, 1, link);
		if (rc) { return rc; }
		const uint64_t now = hrt_absolute_time();
		if (now >= ready_deadline) { break; }
		if (link & 4) { return 0; }
		const uint64_t remaining = ready_deadline - now;
		usleep(remaining < 5000 ? remaining : 5000);
	}
	return -ETIMEDOUT;
}
}
