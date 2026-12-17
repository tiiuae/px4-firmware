/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "phy_platform.hpp"
#include <errno.h>

namespace prodtest
{
/**
 * Final-product identity, loopback, BIST and TDR are deliberately unimplemented.
 * @return -ENOSYS without hardware access.
 * Requires the designer's verified NETC topology, PHY addresses, resets, clocks,
 * RGMII delays and actual DP83867 hardware before replacing this stub.
 */
int phy_dp83867_stub() { return -ENOSYS; }
}
