/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#pragma once
#include "phy.hpp"

namespace prodtest
{
/** Opaque driver generation; never a guessed interface name or MMIO address. */
struct PhySession { uint32_t token{0}; };

/**
 * Claim a reviewed NETC attachment, isolating its physical port with MAC stopped.
 * @param deadline Total operation deadline in HRT us, including cleanup.
 * @return Zero with an owned session, or negative errno with no ownership.
 * The driver journals paged Clause-22 writes and restores on end or lease expiry.
 * Lease duration includes no extra cleanup allowance and is capped at ten seconds.
 * The application reserves cleanup time before this deadline. Watchdog recovery
 * of an abandoned caller is scheduled separately and is not a hard deadline.
 * Currently supports the EVK switch attachment only; no Salukini binding exists.
 */
int phy_begin(const PhyPort &port, PhySession &session, uint64_t deadline);
/** Read a selected PHY Clause-22 register under exclusive driver ownership. */
int phy_read(PhySession &session, unsigned reg, uint16_t &value);
/** Write/journal a register; NETC restores it even after partial PHY setup. */
int phy_write(PhySession &session, unsigned reg, uint16_t value);
/**
 * Exchange exactly one frame using the real NETC DMA path, outside stack traffic.
 * @param length Ethernet header plus payload bytes, excluding FCS.
 * @param received Actual frame size; zero if none arrived.
 * @param deadline Absolute HRT receive deadline in us, bounded by the session.
 * @return Zero on one received frame, negative errno on timeout/DMA/length error.
 * EILSEQ identifies a new physical-MAC receive error (including FCS corruption).
 * Does not compare bytes or retry; consumes no software transmit tap.
 * The caller must first verify PHY loopback/readiness. The first exchange
 * configures/enables the MAC at 1000/full; further PHY writes return EBUSY.
 */
int phy_exchange(PhySession &session, const uint8_t *tx, uint8_t *rx,
		 size_t length, size_t &received, uint64_t deadline);
/**
 * Restore all journaled PHY and saved NETC state, including after failure.
 * Stops the MAC before restoring PHY settings that can change RGMII clocks.
 * @param clean False when unexpected residual receive data must be discarded.
 * @return Zero only if restoration is verified; session is released either way.
 * Failure disables the affected network path and requires reboot before retest.
 */
int phy_end(PhySession &session, bool clean);
/**
 * Validate Realtek identity and enter documented 1000/full PCS loopback.
 * @param stage Receives a static setup-stage/rejection label for failure output.
 * @param deadline Absolute HRT deadline in us, also bounding the readiness wait.
 * @return Zero after link-ready indication, negative errno otherwise.
 * Waits up to 500 ms after mode selection; each MDIO call releases NETC ownership's
 * network lock before sleeping. Caller must end the session even on timeout.
 */
int phy_rtl8211f_enter(PhySession &session, uint32_t &identity, const char *&stage, uint64_t deadline);
/** Explicit placeholder; never reads/writes hardware or claims a working test. */
int phy_dp83867_stub();
}
