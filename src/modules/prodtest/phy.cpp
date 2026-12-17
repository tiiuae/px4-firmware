/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */
#include "phy_platform.hpp"
#include <drivers/drv_hrt.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

namespace prodtest
{
namespace
{
// Static buffers avoid exhausting the shell stack. The caller serializes runs.
uint8_t tx[1514], rx[1514];
bool poisoned;
constexpr uint64_t CleanupReserveUs = 1000000;

/**
 * Fill the shared TX buffer with a broadcast frame and deterministic payload.
 * @param sequence Corpus index, 0..31; also stored in the frame for comparison.
 * @param length Frame size in bytes, including Ethernet header and excluding FCS;
 *               the caller supplies the corpus size for this index, at most 1514.
 * @param run Per-run HRT token in microseconds, used in the source MAC and payload.
 * Caller holds production-operation ownership; this overwrites shared TX storage.
 */
void frame(unsigned sequence, size_t length, uint64_t run)
{
	memset(tx, 0xff, 6);
	tx[6] = 0x02;
	for (unsigned i = 1; i < 6; ++i) { tx[6 + i] = uint8_t(run >> (8 * (i - 1))); }
	tx[12] = 0x88; tx[13] = 0xb5; // IEEE local experimental EtherType.
	memcpy(tx + 14, &run, sizeof(run));
	tx[22] = uint8_t(sequence);
	uint32_t random = 0x7138ab19;
	const unsigned pattern = sequence < 24 ? sequence % 6 : sequence - 18;
	for (size_t i = 23; i < length; ++i) {
		random ^= random << 13; random ^= random >> 17; random ^= random << 5;
		tx[i] = pattern == 0 ? 0 : pattern == 1 ? 0xff : pattern == 2 ? 0x55 :
			pattern == 3 ? 0xaa : pattern == 4 ? uint8_t(i) : pattern == 5 ? uint8_t(random) : uint8_t(1u << (pattern - 6));
	}
}
}

/**
 * Run the reviewed board list and return its result after releasing PHY ownership.
 * @param argc Argument count including prodtest and phy, excluding protocol metadata.
 * @param argv Non-null command arguments; strings are read only and not retained.
 * @param deadline Total absolute HRT deadline in microseconds; zero selects ten seconds.
 * @return Bounded reply; OK requires all frames, no new MAC errors and verified cleanup.
 * Caller serializes operations and shared buffers. The final second is reserved
 * for cleanup, which still runs after test failure/expiry. Failed restoration
 * latches a reboot requirement. Stub slots report NOT_IMPLEMENTED without
 * claiming or accessing hardware.
 */
PhyReply phy_request(int argc, char *argv[], uint64_t deadline)
{
	PhyReply reply;
	if (argc != 2 || strcmp(argv[1], "phy") != 0) {
		reply.status = "INVALID_COMMAND";
		snprintf(reply.text, sizeof(reply.text), "expected prodtest phy; USB control, Ethernet cables disconnected");
		return reply;
	}
	if (poisoned) {
		snprintf(reply.text, sizeof(reply.text), "PHY restoration failed; reboot required");
		return reply;
	}
	const uint64_t run = hrt_absolute_time();
	if (!deadline) { deadline = run + 10000000; }
	const uint64_t test_deadline = deadline > CleanupReserveUs ? deadline - CleanupReserveUs : 0;
	size_t count = 0;
	const PhyPort *ports = phy_ports(count);
	if (!ports || !count || count > 2) {
		snprintf(reply.text, sizeof(reply.text), "invalid board PHY test list");
		return reply;
	}
	size_t used = 0;
	reply.status = "OK";
	for (size_t p = 0; p < count; ++p) {
		const PhyPort &port = ports[p];
		if (port.model == PhyModel::Dp83867Stub) {
			const int rc = phy_dp83867_stub();
			reply.status = "PHY_NOT_IMPLEMENTED";
			used += snprintf(reply.text + used, sizeof(reply.text) - used,
					 "%s%s:id,loop,BIST,TDR=NOT_IMPLEMENTED(%d)", p ? ";" : "", port.name, rc);
			continue;
		}
		PhySession session;
		uint32_t identity = 0;
		unsigned sent = 0, received = 0;
		const char *stage = "begin";
		int rc = hrt_absolute_time() >= test_deadline ? -ETIMEDOUT : phy_begin(port, session, deadline);
		if (!rc && hrt_absolute_time() >= test_deadline) { rc = -ETIMEDOUT; }
		if (!rc) {
			rc = phy_rtl8211f_enter(session, identity, stage, test_deadline);
		}
		for (unsigned sequence = 0; !rc && sequence < 32; ++sequence) {
			static constexpr size_t lengths[] {60, 128, 512, 1514};
			stage = "loopback";
			const uint64_t now = hrt_absolute_time();
			if (now >= test_deadline) { rc = -ETIMEDOUT; break; }
			const size_t length = sequence < 24 ? lengths[sequence / 6] : 1514;
			frame(sequence, length, run);
			memset(rx, 0, sizeof(rx));
			size_t actual = 0;
			const uint64_t packet_deadline = now + 100000 < test_deadline ? now + 100000 : test_deadline;
			++sent;
			rc = phy_exchange(session, tx, rx, length, actual, packet_deadline);
			if (rc == -EILSEQ) { stage = "loopback-MAC-RX"; }
			if (!rc) {
				++received;
				if (actual != length || memcmp(tx, rx, length) != 0) { rc = -EBADMSG; }
			}
		}
		if (!rc && hrt_absolute_time() >= test_deadline) { rc = -ETIMEDOUT; }
		int restored = 0;
		if (session.token) { restored = phy_end(session, rc == 0); }
		if (restored) { poisoned = true; }
		if (!rc && hrt_absolute_time() >= deadline) { stage = "cleanup"; rc = -ETIMEDOUT; }
		if (rc || restored) {
			reply.status = rc == -ETIMEDOUT && !restored ? "EXEC_TIMEOUT" : "PHY_FAILED";
			snprintf(reply.text, sizeof(reply.text), "%s:id=%08" PRIx32 ",stage=%s,err=%d,tx=%u,rx=%u,restore=%d;BIST,TDR=UNSUPPORTED",
				 port.name, identity, stage, rc, sent, received, restored);
		} else {
			snprintf(reply.text, sizeof(reply.text), "%s:id=%08" PRIx32 ",loop=PASS,speed=1000,tx=32,rx=32,restore=PASS;BIST,TDR=UNSUPPORTED",
				 port.name, identity);
		}
		// Only one implemented EVK port; final-product slots are explicit stubs.
		if (count != 1) { reply.status = "PHY_FAILED"; break; }
	}
	return reply;
}
}
