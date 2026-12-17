// Exercise the real service, board manifest and Realtek backend with fault injection.
#include "../phy_platform.hpp"
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <vector>

static uint64_t now = 1000;
static unsigned begins, ends, sent, writes;
static uint16_t control = 0x1140, page = 0xa42;
static uint16_t power = 0x211c;
static uint32_t identity = 0x001cc916;
static bool cable, corrupt, short_frame, missing, begin_fail, write_fail, restore_fail, expired;
static bool bad_control_readback, not_ready, ready_read_fail, loopback_selected;
static bool mac_receive_error;
static bool packet_timeout;
static uint64_t ready_at;
static uint64_t begin_deadline, begin_delay, cleanup_started, cleanup_delay;
static uint64_t last_packet_deadline;
static std::vector<unsigned> lengths;
static std::vector<unsigned> frames;
static std::vector<std::vector<uint8_t>> payloads;
static int fail_corpus = -1;

uint64_t hrt_absolute_time() { return now++; }
int usleep(useconds_t duration) { assert(duration > 0 && duration <= 5000); now += duration; return 0; }
int prodtest::phy_begin(const PhyPort &port, PhySession &session, uint64_t deadline)
{
	++begins;
	begin_deadline = deadline;
	now += begin_delay;
	assert(port.controller == 1 && port.port == 3);
	if (begin_fail) { return -EBUSY; }
	session.token = 12;
	return 0;
}
int prodtest::phy_read(PhySession &session, unsigned reg, uint16_t &value)
{
	assert(session.token == 12);
	assert(page == (reg == 24 ? 0xa43 : 0));
	assert(reg == 0 || reg == 1 || reg == 2 || reg == 3 || reg == 24);
	if (reg == 24) { value = power; return 0; }
	if (reg == 1 && loopback_selected) {
		if (ready_read_fail) { return -EIO; }
		value = !not_ready && now >= ready_at ? 4 : 0;
		return 0;
	}
	value = reg == 0 ? control : reg == 1 ? (cable ? 4 : 0) : reg == 2 ? identity >> 16 : identity & 0xffff;
	return 0;
}
int prodtest::phy_write(PhySession &session, unsigned reg, uint16_t value)
{
	assert(session.token == 12);
	++writes;
	if (write_fail && reg == 0) { return -EIO; }
	if (reg == 31) { page = value; }
	else if (reg == 24) { assert(page == 0xa43 && value == 0x2118); power = value; }
	else {
		assert(reg == 0 && (value & 0x7d40) == 0x4140);
		control = value & ~0x200;
		loopback_selected = true;
		ready_at = now + 20000; // Mode changes do not make the PHY ready immediately.
		if (bad_control_readback) { control &= ~uint16_t(0x40); }
	}
	return 0;
}
int prodtest::phy_exchange(PhySession &session, const uint8_t *tx, uint8_t *rx,
			 size_t length, size_t &received, uint64_t deadline)
{
	assert(session.token == 12 && page == 0 && (control & 0x7d40) == 0x4140);
	assert(now >= ready_at && !not_ready);
	assert(deadline > now && deadline - now <= 100000);
	last_packet_deadline = deadline;
	assert(tx[0] == 0xff && tx[6] == 2 && tx[12] == 0x88 && tx[13] == 0xb5);
	const unsigned corpus = tx[22];
	assert(corpus < 32);
	assert(corpus == sent);
	if (corpus == 0) { assert(length == 60 && tx[23] == 0); }
	if (corpus == 1) { assert(tx[23] == 0xff); }
	if (corpus == 24) { assert(tx[23] == 1); }
	if (corpus == 25) { assert(length == 1514 && tx[23] == 2); }
	if (corpus == 31) { assert(tx[23] == 0x80); }
	++sent;
	lengths.push_back(length);
	frames.push_back(corpus);
	payloads.emplace_back(tx + 22, tx + length);
	if (packet_timeout) { now = deadline; return -ETIMEDOUT; }
	if (mac_receive_error || int(corpus) == fail_corpus) { return -EILSEQ; }
	if (missing) { return -ETIMEDOUT; }
	memcpy(rx, tx, length);
	if (corrupt) { rx[length - 1] ^= 1; }
	received = length - (short_frame ? 1 : 0);
	if (expired) { now += 10000000; }
	return 0;
}
int prodtest::phy_end(PhySession &session, bool clean)
{
	assert(session.token == 12);
	assert(clean == (sent == 32 && !corrupt && !short_frame && !missing && !expired && fail_corpus < 0));
	++ends;
	cleanup_started = now;
	now += cleanup_delay;
	page = 0xa42; control = 0x1140; power = 0x211c; session.token = 0;
	return restore_fail ? -EIO : 0;
}
static prodtest::PhyReply run(uint64_t deadline = 0)
{
	char app[] = "prodtest", command[] = "phy";
	char *args[] = {app, command, nullptr};
	return prodtest::phy_request(2, args, deadline);
}
static void reset()
{
	control = 0x1140; page = 0xa42; power = 0x211c; identity = 0x001cc916;
	corrupt = short_frame = missing = begin_fail = write_fail = restore_fail = expired = cable = false;
	bad_control_readback = not_ready = ready_read_fail = loopback_selected = false;
	mac_receive_error = false;
	packet_timeout = false;
	begin_deadline = begin_delay = cleanup_started = cleanup_delay = last_packet_deadline = 0;
	fail_corpus = -1;
	ready_at = 0;
	begins = ends = sent = writes = 0;
	lengths.clear();
	frames.clear();
	payloads.clear();
}
int main()
{
	char app[] = "prodtest", command[] = "phy", extra[] = "bad";
	char *args[] = {app, command, extra, nullptr};
	assert(strcmp(prodtest::phy_request(3, args).status, "INVALID_COMMAND") == 0 && begins == 0);
	reset();
	size_t count = 0;
	const auto *ports = prodtest::phy_ports(count);
#ifdef TEST_SALUKINI
	assert(count == 2 && ports[0].controller == UINT32_MAX && ports[1].port == UINT32_MAX);
	const auto stub = run();
	assert(strcmp(stub.status, "PHY_NOT_IMPLEMENTED") == 0);
	assert(strstr(stub.text, "PHY1:") && strstr(stub.text, "PHY2:"));
	assert(strlen(stub.text) <= 160 && begins == 0 && writes == 0 && ends == 0);
#else
	assert(count == 1 && strcmp(ports[0].name, "ETH3") == 0);
	reset();
	const auto good = run();
	assert(strcmp(good.status, "OK") == 0 && strlen(good.text) <= 160);
	assert(sent == 32 && begins == 1 && ends == 1 && page == 0xa42 && control == 0x1140);
	assert(lengths[0] == 60 && lengths[6] == 128 && lengths[12] == 512 && lengths[18] == 1514);
	const auto forward_lengths = lengths;
	const auto forward_payloads = payloads;
	reset();
	assert(strcmp(run().status, "OK") == 0 && sent == 32);
	for (unsigned i = 0; i < 32; ++i) {
		assert(frames[i] == i && lengths[i] == forward_lengths[i]);
		assert(payloads[i] == forward_payloads[i]);
	}
	// Repeatability must not change coverage or conceal the same bad payload.
	reset(); fail_corpus = 25;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && sent == 26 && ends == 1);
	reset(); fail_corpus = 25;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && sent == 26 && ends == 1);
	reset(); begin_fail = true;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && ends == 0 && writes == 0);
	reset(); identity = 0x001cc878;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && writes == 1 && ends == 1 && sent == 0);
	reset(); cable = true;
	const auto connected = run();
	assert(strcmp(connected.status, "PHY_FAILED") == 0 && writes == 1 && ends == 1 && sent == 0);
	assert(strstr(connected.text, "stage=cable-connected,err=-16"));
	assert(strlen(connected.text) <= 160);
	const uint16_t busy_bits[] {0x8000, 0x4000, 0x0800, 0x0400};
	const char *busy_stages[] {"stage=PHY-reset,", "stage=PHY-loopback-active,", "stage=PHY-power-down,", "stage=PHY-isolated,"};
	for (unsigned i = 0; i < 4; ++i) {
		reset(); control |= busy_bits[i];
		const auto busy = run();
		assert(strcmp(busy.status, "PHY_FAILED") == 0 && writes == 1 && ends == 1 && sent == 0);
		assert(strstr(busy.text, busy_stages[i]) && strstr(busy.text, "err=-16"));
		assert(strlen(busy.text) <= 160);
	}
	reset(); write_fail = true;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && ends == 1 && sent == 0);
	reset(); bad_control_readback = true;
	const auto gated = run();
	assert(strcmp(gated.status, "PHY_FAILED") == 0 && ends == 1 && sent == 0);
	assert(strstr(gated.text, "stage=loopback-setup,err=-5"));
	reset(); not_ready = true;
	const uint64_t wait_started = now;
	const auto unready = run();
	assert(strcmp(unready.status, "EXEC_TIMEOUT") == 0 && sent == 0 && ends == 1);
	assert(strstr(unready.text, "stage=loopback-ready,err=-110"));
	assert(now - wait_started >= 500000 && now - wait_started < 506000);
	reset(); ready_read_fail = true;
	const auto read_failed = run();
	assert(strcmp(read_failed.status, "PHY_FAILED") == 0 && sent == 0 && ends == 1);
	assert(strstr(read_failed.text, "stage=loopback-ready,err=-5"));
	reset();
	const uint64_t short_started = now;
	const auto short_budget = run(now + 10000);
	assert(strcmp(short_budget.status, "EXEC_TIMEOUT") == 0 && begins == 0 && writes == 0 && ends == 0);
	assert(now - short_started < 11000);
	reset();
	assert(strcmp(run(now + 1000000).status, "EXEC_TIMEOUT") == 0 && begins == 0);
	reset(); cleanup_delay = 900000;
	const uint64_t setup_total_deadline = now + 1010000;
	const auto setup_timeout = run(setup_total_deadline);
	assert(strcmp(setup_timeout.status, "EXEC_TIMEOUT") == 0 && sent == 0 && ends == 1);
	assert(strstr(setup_timeout.text, "stage=loopback-ready"));
	assert(begin_deadline == setup_total_deadline && now < setup_total_deadline);
	assert(cleanup_started <= setup_total_deadline - 1000000 + 5000);
	reset(); begin_delay = 10000;
	assert(strcmp(run(now + 1005000).status, "EXEC_TIMEOUT") == 0 && begins == 1 && ends == 1 && writes == 0);
	reset(); packet_timeout = true; cleanup_delay = 900000;
	const uint64_t packet_total_deadline = now + 1050000;
	const auto packet_expired = run(packet_total_deadline);
	assert(strcmp(packet_expired.status, "EXEC_TIMEOUT") == 0 && sent == 1 && ends == 1);
	assert(begin_deadline == packet_total_deadline && last_packet_deadline == packet_total_deadline - 1000000);
	assert(cleanup_started >= last_packet_deadline && now < packet_total_deadline);
	assert(strstr(packet_expired.text, "restore=0"));
	reset(); cleanup_delay = 1100000;
	const auto late_cleanup = run(now + 1050000);
	assert(strcmp(late_cleanup.status, "EXEC_TIMEOUT") == 0 && sent == 32 && ends == 1);
	assert(strstr(late_cleanup.text, "stage=cleanup,err=-110") && strstr(late_cleanup.text, "restore=0"));
	reset(); corrupt = true;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && sent == 1 && ends == 1);
	reset(); short_frame = true;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && ends == 1);
	reset(); missing = true;
	assert(strcmp(run().status, "EXEC_TIMEOUT") == 0 && ends == 1);
	reset(); mac_receive_error = true;
	const auto mac_failed = run();
	assert(strcmp(mac_failed.status, "PHY_FAILED") == 0 && ends == 1 && sent == 1);
	assert(strstr(mac_failed.text, "stage=loopback-MAC-RX,err=-84"));
	assert(strstr(mac_failed.text, "restore=0") && strlen(mac_failed.text) <= 160);
	reset(); expired = true;
	assert(strcmp(run().status, "EXEC_TIMEOUT") == 0 && ends == 1);
	reset();
	assert(strcmp(run(now).status, "EXEC_TIMEOUT") == 0 && begins == 0);
	reset(); restore_fail = true;
	assert(strcmp(run().status, "PHY_FAILED") == 0 && ends == 1);
	const auto blocked = run();
	assert(strcmp(blocked.status, "PHY_FAILED") == 0 && begins == 1);
#endif
}
