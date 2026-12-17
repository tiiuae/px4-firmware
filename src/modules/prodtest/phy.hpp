/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace prodtest
{
struct PhyReply {
	const char *status{"PHY_FAILED"};
	char text[161] {};
};

enum class PhyModel { Rtl8211f, Dp83867Stub };

/** Board-owned test slot. Stub slots have no controller or port binding. */
struct PhyPort {
	const char *name;
	PhyModel model;
	unsigned controller;
	unsigned port;
};

/** Return the board's complete reviewed list, including unimplemented slots. */
const PhyPort *phy_ports(size_t &count);

/**
 * Run all reviewed PHY slots sequentially without Ethernet cables, using USB control.
 * @param argc Complete arguments after protocol metadata removal; must be two.
 * @param argv Arguments beginning with prodtest phy.
 * @param deadline Absolute HRT deadline in us including cleanup; zero selects ten seconds.
 * @return Bounded summary, OK only after exact packet comparison and restoration.
 * Caller holds production-operation ownership. PHY access/forwarding is exclusively
 * claimed through NETC. Testing stops one second before the deadline to reserve
 * cleanup time; insufficient budgets are rejected before hardware access. Failed
 * cleanup blocks further PHY runs until reboot. A late successful cleanup reports
 * EXEC_TIMEOUT. Blocking hardware calls/scheduling can overrun this cooperative
 * budget; safety restoration still runs. The caller emits the final summary after
 * cleanup. Every run uses the same complete corpus order.
 * Host tests cannot qualify the physical path or RGMII timing.
 */
PhyReply phy_request(int argc, char *argv[], uint64_t deadline = 0);
}
