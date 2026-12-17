// Compile the real CLI against deterministic topic samples. Preserve the
// existing text and exit behavior, including accepting trailing status args.
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>
#include <unistd.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/board_common.h>
static std::string output;
bool published[4][4] {};
static unsigned guid_calls;
static bool protocol_fixture;
static uint64_t fixture_now = 1001500;
static uint64_t fixture_clock_step;
static uint64_t fixture_guid_duration;
static bool fixture_escape;
static bool fixture_worst_escape;
static bool fixture_overlap;
static bool fixture_overlap_diag;
extern "C" int prodtest_main(int argc, char *argv[]);
static constexpr char FixtureGuid[] = "0011000000000000000059ed66281d44c27b";
static_assert(sizeof(FixtureGuid) == PX4_GUID_FORMAT_SIZE, "GUID fixture size");
enum class GuidBehavior { Valid, Negative, WrongLength, ShortString, Unterminated };
static GuidBehavior guid_behavior = GuidBehavior::Valid;
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
static unsigned heap_samples;
static int fixture_heap_start = 1000;
static int fixture_heap_end = 1064;
#endif
extern "C" int board_get_px4_guid_formated(char *buffer, int size)
{
	assert(size == PX4_GUID_FORMAT_SIZE); // The i.MX RT API needs its exact size.
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(protocol_fixture || heap_samples % 2 == 1); // Entry sampling must precede the operation.
#endif
	++guid_calls;
	fixture_now += fixture_guid_duration;
	if (fixture_overlap) {
		fixture_overlap = false;
		char app[] = "prodtest", ver[] = "ver", id[] = "--request-id", value[] = "ffff";
		char timeout[] = "--timeout-ms", ms[] = "10";
		char diag[] = "--diag";
		char *args[] = {app, ver, id, value, timeout, ms, diag, nullptr};
		assert(prodtest_main(fixture_overlap_diag ? 7 : 6, args) == 1);
		assert(prodtest_main(2, args) == 1); // Legacy manual requests share ownership.
	}

	if (guid_behavior == GuidBehavior::Negative) { return -1; }
	memcpy(buffer, FixtureGuid, sizeof(FixtureGuid));
	if (fixture_escape) {
		const unsigned char special[] = {'"', '\\', '\n', '\r', '\t', 1, 0x80};
		memcpy(buffer, special, sizeof(special));
	}
	if (fixture_worst_escape) { memset(buffer, 0x80, size - 1); }
	if (guid_behavior == GuidBehavior::WrongLength) { return PX4_GUID_FORMAT_SIZE - 2; }
	if (guid_behavior == GuidBehavior::ShortString) { buffer[4] = '\0'; }
	if (guid_behavior == GuidBehavior::Unterminated) { buffer[size - 1] = 'x'; }
	return PX4_GUID_FORMAT_SIZE - 1;
}
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
#include <nuttx/sched.h>
#include <malloc.h>
#include <unistd.h>
static unsigned diagnostic_samples;
static unsigned fixture_shell_tasks = 1;
static bool in_scheduler_callback;
static struct tcb_s current_task {TCB_FLAG_TTYPE_TASK, "prodtest", 2048};
static size_t fixture_stack_used = 768;
static bool fixture_tcb_available = true;
static unsigned stack_samples;
static const std::string stack_suffix =
#ifdef CONFIG_STACK_COLORATION
	", stack_size_bytes=2048, stack_used_bytes=768, stack_free_bytes=1280";
#else
	", stack_monitoring=unavailable";
#endif
struct tcb_s *nxsched_get_tcb(pid_t pid)
{
	assert(!in_scheduler_callback && pid == getpid());
	return fixture_tcb_available ? &current_task : nullptr;
}
size_t up_check_tcbstack(struct tcb_s *tcb)
{
	assert(!in_scheduler_callback && tcb == &current_task);
	++stack_samples;
	return fixture_stack_used;
}
void nxsched_foreach(nxsched_foreach_t callback, void *arg)
{
	++diagnostic_samples;
	in_scheduler_callback = true;
	struct tcb_s unrelated {TCB_FLAG_TTYPE_TASK, "mavlink_shell_other"};
	struct tcb_s thread {TCB_FLAG_TTYPE_PTHREAD, "mavlink_shell"};
	struct tcb_s kernel {TCB_FLAG_TTYPE_KERNEL, "mavlink_shell"};
	struct tcb_s shell {TCB_FLAG_TTYPE_TASK, "mavlink_shell"};
	callback(&unrelated, arg);
	callback(&thread, arg);
	callback(&kernel, arg);
	for (unsigned i = 0; i < fixture_shell_tasks; ++i) { callback(&shell, arg); }
	in_scheduler_callback = false;
}
struct mallinfo mallinfo()
{
	assert(!in_scheduler_callback);
	const bool entry = heap_samples++ % 2 == 0;
	if (!protocol_fixture) {
		assert(entry ? heap_samples == guid_calls * 2 + 1 : heap_samples == guid_calls * 2);
	}

	if (!protocol_fixture && !entry && guid_behavior == GuidBehavior::Valid) {
		assert(output.find("PX4GUID: ") == 0); // Exit includes GUID output.
	}

	struct mallinfo memory {};
	memory.arena = 124520;
	memory.uordblks = entry ? fixture_heap_start : fixture_heap_end;
	memory.fordblks = memory.arena - memory.uordblks;
	memory.mxordblk = entry ? 99000 : 98765;
	memory.usmblks = heap_samples == 1 ? 1800 : 2000; // Peak persists across calls.
	return memory;
}
#endif
int test_printf(const char *format, ...)
{
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(!in_scheduler_callback);
	if (strncmp(format, "@PT_DIAG", 8) == 0) {
		assert(heap_samples % 2 == 0);
		assert(lseek(STDOUT_FILENO, 0, SEEK_CUR) > 0); // Result already serialized and flushed.
	}
	if (strcmp(format, "prodtest ver: %s") == 0) {
		assert(heap_samples % 2 == 0); // Summary reporting follows exit sampling.
	}
#endif
	char buffer[1024];
	va_list args;
	va_start(args, format);
	int n = vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);
	assert(n >= 0 && size_t(n) < sizeof(buffer));
#if defined(PRODTEST_TEST_RAW_LOG_BUFFER_SIZE)
	// A successful host printf must not hide truncation in px4_log_raw().
	assert(size_t(n) < PRODTEST_TEST_RAW_LOG_BUFFER_SIZE);
#endif
	output += buffer;
	return n;
}
uint64_t hrt_absolute_time()
{
	const uint64_t now = fixture_now;
	fixture_now += fixture_clock_step;
	return now;
}
#include "../prodtest_main.cpp"
static uint32_t rtc_seconds = 1794214114;
static bool rtc_running = true;
static unsigned rtc_reads, rtc_writes;
static int rtc_error;
static bool rtc_overlap;
static uint64_t rtc_deadline;
static uint32_t rtc_elapsed;
int prodtest::rtc_get(uint32_t &seconds, bool &running, uint64_t deadline)
{
	++rtc_reads;
	rtc_deadline = deadline;
	fixture_now += uint64_t(rtc_elapsed) * 1000000;
	rtc_seconds += rtc_elapsed;
	seconds = rtc_seconds;
	running = rtc_running;
	return rtc_error;
}
int prodtest::rtc_set(uint32_t seconds, uint64_t deadline)
{
	++rtc_writes;
	rtc_deadline = deadline;

	if (rtc_overlap) {
		rtc_overlap = false;
		char app[] = "prodtest", command[] = "rtc", get[] = "get";
		char *args[] = {app, command, get, nullptr};
		assert(prodtest_main(3, args) == 1);
	}

	if (!rtc_error) { rtc_seconds = seconds; rtc_running = true; }

	return rtc_error;
}
static uint64_t sdcard_deadline;
static uint64_t phy_deadline;
static const char *phy_status = "OK";
prodtest::PhyReply prodtest::phy_request(int argc, char *argv[], uint64_t deadline)
{
	assert(argc >= 2 && strcmp(argv[1], "phy") == 0);
	phy_deadline = deadline;
	PhyReply reply;
	reply.status = argc == 2 ? phy_status : "INVALID_COMMAND";
	snprintf(reply.text, sizeof(reply.text), "ETH3:loop=PASS,restore=PASS;BIST,TDR=UNSUPPORTED");
	return reply;
}
static const char *sdcard_status = "OK";
prodtest::SdcardReply prodtest::sdcard_request(int argc, char *argv[], uint64_t deadline)
{
	assert(argc >= 2 && strcmp(argv[1], "sdcard") == 0);
	sdcard_deadline = deadline;
	SdcardReply reply;
	reply.status = argc == 2 ? sdcard_status : "INVALID_COMMAND";
	// Near-maximum payload checks framing capacity and newline escaping.
	memset(reply.text, 'x', sizeof(reply.text) - 1);
	reply.text[20] = '\n';
	reply.text[40] = '\n';
	reply.text[60] = '\n';
	return reply;
}
#if defined(PRODTEST_EEPROM)
static unsigned eeprom_calls;
static uint64_t eeprom_deadline;
static const char *eeprom_status = "OK";
static constexpr char EepromSuccess[] =
	"EEPROM: OK page=0x0fe0 bytes=30\n"
	"pattern_readback: compared=30 mismatches=0\n"
	"restore_readback: compared=30 mismatches=0";
prodtest::EepromReply prodtest::eeprom_request(int argc, char *argv[], uint64_t deadline)
{
	assert(argc >= 2 && strcmp(argv[1], "eeprom") == 0);
	++eeprom_calls;
	eeprom_deadline = deadline;
	EepromReply reply;
	reply.status = argc == 2 ? eeprom_status : "INVALID_COMMAND";
	if (strcmp(reply.status, "OK") == 0) {
		snprintf(reply.text, sizeof(reply.text), "%s", EepromSuccess);
	} else {
		snprintf(reply.text, sizeof(reply.text), "EEPROM fixture: %s", reply.status);
	}
	return reply;
}
#endif
#if defined(PRODTEST_CAN_EVK)
static std::vector<std::string> can_arguments;
static uint64_t can_deadline;
static const char *can_status = "OK";
prodtest::CanReply prodtest::can_request(int argc, char *argv[], uint64_t deadline)
{
	can_arguments.clear();
	for (int i = 0; i < argc; ++i) { can_arguments.emplace_back(argv[i]); }
	can_deadline = deadline;
	CanReply reply;
	reply.status = can_status;
	snprintf(reply.text, sizeof(reply.text), "CAN echo: READY\nCAN mode: Classical\nBitrate: 1000000 bit/s");
	return reply;
}
#endif
static std::vector<std::string> uart_arguments;
static uint64_t uart_deadline;
static uint64_t fixture_uart_duration;
static const char *uart_status = "OK";
prodtest::UartReply prodtest::uart_request(int argc, char *argv[], uint64_t deadline)
{
	uart_arguments.clear();
	for (int i = 0; i < argc; ++i) { uart_arguments.emplace_back(argv[i]); }
	uart_deadline = deadline;
	fixture_now += fixture_uart_duration;
	UartReply reply;
	reply.status = uart_status;
	snprintf(reply.text, sizeof(reply.text), "UART echo: stopped\nActive port: none");
	return reply;
}
static unsigned pwm_calls, pwm_width;
static bool pwm_restore, pwm_overlap;
static int pwm_result;
static uint64_t fixture_pwm_duration;
unsigned prodtest::pwm_channel_count() { return 4; }
int prodtest::pwm_apply(unsigned pulse_us, bool restore)
{
	++pwm_calls;
	fixture_now += fixture_pwm_duration;
	pwm_width = pulse_us;
	pwm_restore = restore;
	if (pwm_overlap) {
		pwm_overlap = false;
		char app[] = "prodtest", command[] = "pwm", value[] = "1000";
		char *args[] = {app, command, value, nullptr};
		assert(prodtest_main(3, args) == 1);
	}
	return pwm_result;
}
// Capture actual stdio protocol output, independently of the PX4 raw-log stub.
static std::string invoke(std::vector<std::string> words, int expected)
{
	std::vector<char *> args;
	for (auto &word : words) { args.push_back(&word[0]); }
	args.push_back(nullptr);
	FILE *capture = tmpfile();
	assert(capture);
	fflush(stdout);
	const int saved = dup(STDOUT_FILENO);
	assert(saved >= 0 && dup2(fileno(capture), STDOUT_FILENO) >= 0);
	assert(prodtest_main(words.size(), args.data()) == expected);
	fflush(stdout);
	assert(dup2(saved, STDOUT_FILENO) >= 0);
	close(saved);
	rewind(capture);
	std::string wire;
	char buffer[256];
	size_t count;
	while ((count = fread(buffer, 1, sizeof(buffer), capture))) { wire.append(buffer, count); }
	fclose(capture);
	return wire;
}

static int pwm_tests()
{
	for (const std::string value : {"-1", "+1", "1.5", "nan", "", "2001", "999999999999999999999999", "1000x", " 1"}) {
		invoke({"prodtest", "pwm", value}, 1);
	}
	invoke({"prodtest", "pwm"}, 1);
	invoke({"prodtest", "pwm", "1500", "extra"}, 1);
	invoke({"prodtest", "pwm", "1500", "extra", "--request-id", "002a", "--timeout-ms", "10"}, 1);
	assert(pwm_calls == 0 && guid_calls == 0);
	for (unsigned width : {0u, 1u, 1000u, 1500u, 2000u}) {
		invoke({"prodtest", "pwm", std::to_string(width)}, 0);
		assert(pwm_width == width && !pwm_restore);
	}
	invoke({"prodtest", "pwm", "off"}, 0);
	assert(pwm_restore);
	pwm_overlap = true;
	const unsigned before = pwm_calls;
	invoke({"prodtest", "pwm", "1000"}, 0);
	assert(pwm_calls == before + 1 && output.find("prodtest pwm: BUSY") != std::string::npos);
	pwm_result = -5;
	invoke({"prodtest", "pwm", "1500"}, 1);
	assert(output.find("FAILED (-5)") != std::string::npos);
	pwm_result = 0;
	invoke({"prodtest", "pwm", "0"}, 0);
	assert(output.find("4 PWM outputs=0 us, frequency=400 Hz (GPIO low)") != std::string::npos);
	assert(guid_calls == 0);
	puts("PWM CLI: dispatch, validation, repeated commands, BUSY and errors passed");
	return 0;
}

static int pwm_protocol_tests()
{
	protocol_fixture = true;
	const std::string prefix = "@PT_RESULT {\"v\":1,\"id\":\"002a\",\"status\":\"";
	const std::vector<std::string> request = {"prodtest", "pwm", "1500", "--request-id", "002a", "--timeout-ms", "10"};
	for (unsigned width : {0u, 1u, 1000u, 1500u, 2000u}) {
		auto words = request;
		words[2] = std::to_string(width);
		const auto wire = invoke(words, 0);
		assert(wire.find(prefix + "OK\",\"command_exit_code\":null,\"output\":\"4 PWM outputs=" + std::to_string(width)) == 0);
		assert(pwm_width == width && !pwm_restore);
		assert(wire.find('\n') == wire.size() - 1);
	}
	const auto off = invoke({"prodtest", "pwm", "off", "--request-id", "002a", "--timeout-ms", "10"}, 0);
	assert(pwm_restore && off.find("4 PWM outputs restored to pre-test configuration") != std::string::npos);
	assert(invoke({"prodtest", "pwm", "--timeout-ms", "10", "1500", "--request-id", "002a"}, 0).find(prefix + "OK") == 0);
	const unsigned before = pwm_calls;
	for (const std::string value : {"-1", "+1", "1.5", "", "2001", "99999999999999999999"}) {
		auto words = request;
		words[2] = value;
		assert(invoke(words, 1).find(prefix + "INVALID_COMMAND") == 0);
	}
	for (const auto &words : std::vector<std::vector<std::string>> {
		{"prodtest", "pwm", "off", "--request-id", "002a"},
		{"prodtest", "pwm", "off", "--timeout-ms", "10"},
		{"prodtest", "pwm", "off", "--request-id", "002a", "--timeout-ms", "0"},
		{"prodtest", "pwm", "off", "--request-id", "002a", "--timeout-ms", "10", "--timeout-ms", "10"},
		{"prodtest", "pwm", "off", "--request-id", "002a", "--timeout-ms", "10", "--request-id", "beef"},
		{"prodtest", "pwm", "off", "--request-id", "002a", "--timeout-ms", "10", "--unknown"},
		{"prodtest", "pwm", "--request-id", "002a", "--timeout-ms", "10"}}) {
		assert(invoke(words, 1).find("INVALID_COMMAND") != std::string::npos);
	}
	assert(pwm_calls == before && guid_calls == 0);
	pwm_result = -5;
	assert(invoke(request, 1).find(prefix + "OPERATION_FAILED\",\"command_exit_code\":null,\"output\":null,\"message\":\"FAILED (-5)\"") == 0);
	pwm_result = -16; // EBUSY: hardware resources claimed by another owner.
	assert(invoke(request, 1).find(prefix + "BUSY") == 0);
	pwm_result = 0;
	fixture_clock_step = 10000;
	const unsigned calls = pwm_calls;
	assert(invoke(request, 1).find(prefix + "EXEC_TIMEOUT") == 0);
	assert(pwm_calls == calls);
	fixture_clock_step = 0;
	fixture_pwm_duration = 10000;
	assert(invoke(request, 1).find("output may have changed and is not rolled back") != std::string::npos);
	assert(pwm_calls == calls + 1 && pwm_width == 1500); // No automatic zero/off on expiry.
	fixture_pwm_duration = 0;
	pwm_overlap = true;
	assert(invoke(request, 0).find(prefix + "OK") == 0);
	assert(output == "prodtest pwm: BUSY\n");
	output.clear();
	auto diag = request;
	diag.push_back("--diag");
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	const unsigned samples = heap_samples;
	assert(invoke(diag, 0).find(prefix + "OK") == 0);
	assert(heap_samples == samples + 2 && output.find("@PT_DIAG id=002a,") == 0);
	output.clear();
#else
	const unsigned last_calls = pwm_calls;
	assert(invoke(diag, 1).find("Diagnostics are disabled") != std::string::npos);
	assert(pwm_calls == last_calls);
#endif
	assert(invoke(request, 0).find(prefix + "OK") == 0);
	assert(output.empty() && guid_calls == 0);
	puts("PWM protocol: shared framing, metadata, dispatch, failures, deadlines and held output passed");
	return 0;
}

static int protocol_tests()
{
	protocol_fixture = true;
	const std::vector<std::string> request = {"prodtest", "ver", "--request-id", "002a", "--timeout-ms", "10"};
	const std::string prefix = "@PT_RESULT {\"v\":1,\"id\":\"002a\",\"status\":\"";
	for (unsigned i = 0; i < 100; ++i) {
		assert(invoke(request, 0) == prefix + "OK\",\"command_exit_code\":null,\"output\":\"PX4GUID: "
		       + FixtureGuid + "\\u000a\"}\n");
	}
	assert(guid_calls == 100);
	// Option order and uint32 upper boundary.
	assert(invoke({"prodtest", "ver", "--timeout-ms", "4294967295", "--request-id", "0000"}, 0).find("\"id\":\"0000\"") != std::string::npos);
	for (const std::string value : {"0", "-1", "+1", "", "1x", "1.5", "4294967296", "99999999999999999999", "1\n"}) {
		auto words = request;
		words[5] = value;
		assert(invoke(words, 1).find(prefix + "INVALID_COMMAND") == 0);
	}
	for (const std::string value : {"002A", "abc", "abcde", "zzzz", "00\n0", "\"bad"}) {
		auto words = request;
		words[3] = value;
		assert(invoke(words, 1).find("\"id\":null,\"status\":\"INVALID_COMMAND\"") != std::string::npos);
	}
	for (const auto &tail : std::vector<std::vector<std::string>> {
		{"extra"}, {"--timeout-ms", "1"}, {"--request-id", "002a"}, {"--request-id", "beef"}, {"--"}}) {
		auto words = request;
		words.insert(words.end(), tail.begin(), tail.end());
		assert(invoke(words, 1).find("\"status\":\"INVALID_COMMAND\"") != std::string::npos);
	}
	assert(invoke({"prodtest", "ver", "--request-id", "002a"}, 1).find(prefix + "INVALID_COMMAND") == 0);
	assert(invoke({"prodtest", "ver", "--timeout-ms", "10"}, 1).find("\"id\":null") != std::string::npos);
	assert(invoke({"prodtest", "ver", "--request-id", "--timeout-ms", "10"}, 1).find("INVALID_COMMAND") != std::string::npos);
	assert(invoke({"prodtest", "ver", "--request-id", "002a", "--timeout-ms"}, 1).find(prefix + "INVALID_COMMAND") == 0);
	assert(invoke({"prodtest", "ver", "--request-id", "002a", "--request-id", "beef", "--timeout-ms", "10"}, 1)
	       .find("\"id\":null,\"status\":\"INVALID_COMMAND\"") != std::string::npos);
	assert(guid_calls == 101); // Malformed requests must never touch the board API.
	auto unsupported = request;
	unsupported[1] = "exec";
	assert(invoke(unsupported, 1).find(prefix + "UNSUPPORTED_COMMAND") == 0);
	assert(guid_calls == 101);

	fixture_escape = true;
	const auto escaped = invoke(request, 0);
	assert(escaped.find("PX4GUID: \\\"\\\\\\u000a\\u000d\\u0009\\u0001\\u0080") != std::string::npos);
	assert(escaped.find('\n') == escaped.size() - 1); // Exactly one physical line.
	fixture_escape = false;
	for (GuidBehavior failure : {GuidBehavior::Negative, GuidBehavior::WrongLength,
		     GuidBehavior::ShortString, GuidBehavior::Unterminated}) {
		guid_behavior = failure;
		assert(invoke(request, 1) == prefix + "GUID_READ_FAILED\",\"command_exit_code\":null,\"output\":null,"
		       "\"message\":\"Board GUID API returned an invalid length or termination.\"}\n");
	}
	guid_behavior = GuidBehavior::Valid;
	fixture_guid_duration = 9999;
	assert(invoke(request, 0).find(prefix + "OK") == 0);
	for (uint64_t duration : {10000, 10001}) {
		fixture_guid_duration = duration;
		assert(invoke(request, 1).find(prefix + "EXEC_TIMEOUT") == 0);
	}
	guid_behavior = GuidBehavior::Negative;
	assert(invoke(request, 1).find(prefix + "EXEC_TIMEOUT") == 0); // Deadline takes precedence.
	guid_behavior = GuidBehavior::Valid;
	fixture_guid_duration = 0;
	assert(invoke({"prodtest", "ver", "--request-id", "ffff", "--timeout-ms", "1"}, 0).find("\"status\":\"OK\"") != std::string::npos);
	fixture_clock_step = 10000;
	const unsigned before = guid_calls;
	assert(invoke(request, 1).find("Deadline expired before GUID read") != std::string::npos);
	assert(guid_calls == before);
	fixture_clock_step = 0;
	assert(output.empty());
	fixture_overlap = true;
	const auto overlap = invoke(request, 0);
	assert(overlap.find("@PT_RESULT {\"v\":1,\"id\":\"ffff\",\"status\":\"BUSY\"") == 0);
	assert(overlap.find("\n" + prefix + "OK") != std::string::npos);
	assert(output == "prodtest ver: BUSY\n");
	output.clear();
	assert(guid_calls == before + 1);
	assert(invoke(request, 0).find(prefix + "OK") == 0); // Ownership released on all paths.
	assert(output.empty()); // No diagnostics or unframed payload on protocol requests.
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(heap_samples == 0 && diagnostic_samples == 0 && stack_samples == 0);
#endif
	// Exercise maximum GUID escaping through the actual CLI/serializer.
	fixture_worst_escape = true;
	std::string expanded;
	for (unsigned i = 0; i < PX4_GUID_FORMAT_SIZE - 1; ++i) { expanded += "\\u0080"; }
	assert(invoke(request, 0) == prefix + "OK\",\"command_exit_code\":null,\"output\":\"PX4GUID: "
	       + expanded + "\\u000a\"}\n");
	fixture_worst_escape = false;
	// A full buffer stays terminated and rejects extra bytes. Worst-case JSON
	// expansion must also refuse overflow rather than overwrite the response.
	ResultFrame full;
	assert(full.append(std::string(511, 'x').c_str()));
	assert(!full.append('x') && strlen(full.data()) == 511);
	ResultFrame fits;
	assert(fits.quoted(std::string(84, char(0x80)).c_str()));
	assert(strlen(fits.data()) == 506);
	ResultFrame exceeds;
	assert(!exceeds.quoted(std::string(85, char(0x80)).c_str()));
	assert(strlen(exceeds.data()) <= 511);
	puts("protocol: framing, escaping, validation, direct failures, overlap and deadline checks passed");
	return 0;
}

static int protocol_diagnostic_tests()
{
	protocol_fixture = true;
	std::vector<std::string> request = {"prodtest", "ver", "--diag", "--request-id", "002a", "--timeout-ms", "10"};
	const std::string prefix = "@PT_RESULT {\"v\":1,\"id\":\"002a\",\"status\":\"";
	auto duplicate = request;
	duplicate.push_back("--diag");
	assert(invoke(duplicate, 1).find(prefix + "INVALID_COMMAND") == 0);
	assert(invoke({"prodtest", "ver", "--diag"}, 1).find("INVALID_COMMAND") != std::string::npos);
	assert(guid_calls == 0 && output.empty());
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	for (int delta : {64, 0, -64}) {
		fixture_heap_end = fixture_heap_start + delta;
		const unsigned samples = heap_samples;
		const auto wire = invoke(request, 0);
		assert(wire.find(prefix + "OK") == 0 && wire.find("@PT_DIAG") == std::string::npos);
		assert(heap_samples == samples + 2);
		assert(output.find("@PT_DIAG id=002a, shell_tasks=1,") == 0);
		assert(output.find("heap_used_delta_bytes=" + std::to_string(delta) + ",") != std::string::npos);
		assert(output.find("heap_used_start_bytes=1000, heap_used_end_bytes=" + std::to_string(fixture_heap_end)) != std::string::npos);
		assert(output.find("heap_peak_used_bytes=2000" + stack_suffix + "\n") != std::string::npos);
		assert(output.find('\n') == output.size() - 1);
		output.clear();
	}
	for (GuidBehavior failure : {GuidBehavior::Negative, GuidBehavior::WrongLength,
		     GuidBehavior::ShortString, GuidBehavior::Unterminated}) {
		guid_behavior = failure;
		const unsigned samples = heap_samples;
		assert(invoke(request, 1).find(prefix + "GUID_READ_FAILED") == 0);
		assert(heap_samples == samples + 2 && output.find("@PT_DIAG id=002a,") == 0);
		output.clear();
	}
	guid_behavior = GuidBehavior::Valid;
	fixture_guid_duration = 10000;
	assert(invoke(request, 1).find(prefix + "EXEC_TIMEOUT") == 0);
	assert(output.find("@PT_DIAG id=002a,") == 0);
	output.clear();
	fixture_guid_duration = 0;
	fixture_clock_step = 10000;
	const unsigned calls = guid_calls;
	assert(invoke(request, 1).find("Deadline expired before GUID read") != std::string::npos);
	assert(guid_calls == calls && output.find("@PT_DIAG id=002a,") == 0);
	output.clear();
	fixture_clock_step = 0;
	fixture_overlap = fixture_overlap_diag = true;
	const unsigned samples = heap_samples;
	const auto overlap = invoke(request, 0);
	assert(overlap.find("\"status\":\"BUSY\"") != std::string::npos);
	assert(heap_samples == samples + 2); // Busy --diag request did not collect.
	assert(output.find("@PT_DIAG id=ffff") == std::string::npos);
	assert(output.find("@PT_DIAG id=002a,") != std::string::npos);
	output.clear();
	// Omitting --diag still suppresses all protocol monitoring.
	request.erase(request.begin() + 2);
	const unsigned last_samples = heap_samples;
	assert(invoke(request, 0).find(prefix + "OK") == 0);
	assert(heap_samples == last_samples && output.empty());
#else
	assert(invoke(request, 1).find("Diagnostics are disabled in this firmware build.") != std::string::npos);
	assert(guid_calls == 0 && output.empty());
#endif
	puts("protocol diagnostics: opt-in, build gating, fields, error paths and emission order passed");
	return 0;
}

int main(int argc, char *argv[])
{
	if (argc > 1 && strcmp(argv[1], "rtc") == 0) {
		protocol_fixture = true;
		assert(invoke({"prodtest", "rtc", "get"}, 0) == "RTC BBNSM: epoch_seconds=1794214114 running=1\n");
		assert(rtc_deadline == fixture_now + 100000);
		for (const std::string value : {"", "-1", "+1", "1.5", " 1", "1 ", "0x10", "123x",
			     "4294967296", "999999999999999999999999"}) {
			const unsigned reads = rtc_reads, writes = rtc_writes;
			invoke({"prodtest", "rtc", "set", value}, 1);
			assert(rtc_reads == reads && rtc_writes == writes);
		}
		for (const auto &words : std::vector<std::vector<std::string>>{
			     {"prodtest", "rtc"}, {"prodtest", "rtc", "read"}, {"prodtest", "rtc", "set"},
			     {"prodtest", "rtc", "get", "1"}, {"prodtest", "rtc", "set", "1", "extra"}}) {
			const unsigned reads = rtc_reads, writes = rtc_writes;
			invoke(words, 1);
			assert(rtc_reads == reads && rtc_writes == writes);
		}
		for (const std::string value : {"0", "1", "00042", "2147483648", "4294967295"}) {
			invoke({"prodtest", "rtc", "set", value}, 0);
		}
		assert(rtc_seconds == UINT32_MAX && rtc_writes == 5);
		rtc_running = false;
		assert(invoke({"prodtest", "rtc", "get"}, 0) == "RTC BBNSM: epoch_seconds=4294967295 running=0\n");
		rtc_overlap = true;
		invoke({"prodtest", "rtc", "set", "123"}, 0);
		assert(output.find("prodtest rtc: BUSY\n") != std::string::npos && rtc_seconds == 123);
		const auto framed = invoke({"prodtest", "rtc", "get", "--request-id", "002a", "--timeout-ms", "1000"}, 0);
		assert(framed.find("\"status\":\"OK\"") != std::string::npos);
		assert(framed.find("RTC BBNSM: epoch_seconds=123 running=1") != std::string::npos);
		assert(rtc_deadline == fixture_now + 1000000);
		invoke({"prodtest", "rtc", "set", "456", "--request-id", "002b", "--timeout-ms", "1000"}, 0);
		assert(rtc_seconds == 456);
		rtc_elapsed = 3; // A preempted task may read back several seconds later.
		invoke({"prodtest", "rtc", "set", "456", "--request-id", "002b", "--timeout-ms", "10000"}, 0);
		assert(rtc_seconds == 459);
		rtc_elapsed = 0;
		rtc_error = -EIO;
		const auto failed = invoke({"prodtest", "rtc", "set", "789", "--request-id", "002c", "--timeout-ms", "1000"}, 1);
		assert(failed.find("\"status\":\"RTC_FAILED\"") != std::string::npos);
		assert(failed.find("time may have changed or stopped") != std::string::npos);
		rtc_error = -ETIMEDOUT;
		const auto timeout = invoke({"prodtest", "rtc", "get", "--request-id", "002d", "--timeout-ms", "1"}, 1);
		assert(timeout.find("\"status\":\"EXEC_TIMEOUT\"") != std::string::npos);
		return 0;
	}
	if (argc > 1 && strcmp(argv[1], "sdcard") == 0) {
		assert(invoke({"prodtest", "sdcard"}, 0).size() == sizeof(prodtest::SdcardReply{}.text));
		assert(sdcard_deadline == 0);
		invoke({"prodtest", "sdcard", "extra"}, 1);
		const auto framed = invoke({"prodtest", "sdcard", "--request-id", "002a", "--timeout-ms", "10000"}, 0);
		assert(framed.find("\"status\":\"OK\"") != std::string::npos);
		assert(framed.find("\\u000a") != std::string::npos && framed.find('\n') == framed.size() - 1);
		assert(sdcard_deadline == fixture_now + 10000000);
		sdcard_status = "SDCARD_FAILED";
		const auto failed = invoke({"prodtest", "sdcard", "--request-id", "002b", "--timeout-ms", "10000"}, 1);
		assert(failed.find("\"status\":\"SDCARD_FAILED\"") != std::string::npos);
		assert(failed.find("\"output\":null,\"message\":") != std::string::npos);
		assert(failed.find('\n') == failed.size() - 1);
		return 0;
	}
#if defined(PRODTEST_EEPROM)
	if (argc > 1 && strcmp(argv[1], "eeprom") == 0) {
		assert(invoke({"prodtest", "eeprom"}, 0) == std::string(EepromSuccess) + "\n");
		assert(eeprom_calls == 1 && eeprom_deadline == 0);
		assert(invoke({"prodtest", "eeprom", "extra"}, 1) == "EEPROM fixture: INVALID_COMMAND\n");
		const auto framed = invoke({"prodtest", "eeprom", "--request-id", "002a", "--timeout-ms", "1000"}, 0);
		assert(framed.find("\"status\":\"OK\"") != std::string::npos);
		assert(framed.find("EEPROM: OK page=0x0fe0 bytes=30\\u000apattern_readback: compared=30 mismatches=0"
				   "\\u000arestore_readback: compared=30 mismatches=0") != std::string::npos);
		assert(framed.find('\n') == framed.size() - 1); // One frame; payload newlines are escaped.
		assert(eeprom_deadline == fixture_now + 1000000);
		eeprom_status = "EEPROM_RESTORE_FAILED";
		const auto failure = invoke({"prodtest", "eeprom", "--request-id", "002b", "--timeout-ms", "1000"}, 1);
		assert(failure.find("\"status\":\"EEPROM_RESTORE_FAILED\"") != std::string::npos);
		assert(failure.find("pattern_readback:") == std::string::npos);
		return 0;
	}
#endif
	if (argc > 1 && strcmp(argv[1], "phy") == 0) {
		assert(invoke({"prodtest", "phy"}, 0).find("ETH3:loop=PASS") == 0);
		assert(invoke({"prodtest", "phy", "extra"}, 1).find("ETH3:") == 0);
		const std::vector<std::string> request {"prodtest", "phy", "--request-id", "002a", "--timeout-ms", "10000"};
		assert(invoke(request, 0).find("\"status\":\"OK\"") != std::string::npos && phy_deadline > fixture_now);
		phy_status = "PHY_FAILED";
		assert(invoke(request, 1).find("\"status\":\"PHY_FAILED\"") != std::string::npos);
		phy_status = "PHY_NOT_IMPLEMENTED";
		assert(invoke(request, 1).find("\"output\":null,\"message\":") != std::string::npos);
		assert(guid_calls == 0);
		return 0;
	}
	if (argc > 1 && strcmp(argv[1], "reversetext") == 0) {
		assert(invoke({"prodtest", "reversetext", "ABC123"}, 0) == "321CBA\n");
		assert(invoke({"prodtest", "reversetext", "x"}, 0) == "x\n");
		std::string maximum;
		for (unsigned i = 0; i < 128; ++i) { maximum += "Ab9z0C"[i % 6]; }
		for (unsigned i = 0; i < 100; ++i) {
			assert(invoke({"prodtest", "reversetext", maximum}, 0) == std::string(maximum.rbegin(), maximum.rend()) + "\n");
		}
		assert(output.empty()); // No PX4 raw-log buffer or diagnostics on success.
		for (const std::string &bad : std::vector<std::string>{"", "a b", "a;b", "A_B", "a\nb", "a\rb", "\xc3\xa4", std::string(129, 'a')}) {
			output.clear();
			assert(invoke({"prodtest", "reversetext", bad}, 1).empty());
			assert(output.find("expected one payload") != std::string::npos);
		}
		assert(invoke({"prodtest", "reversetext"}, 1).empty());
		assert(invoke({"prodtest", "reversetext", "ABC", "extra"}, 1).empty());
		const auto tagged = invoke({"prodtest", "reversetext", "ABC123", "--request-id", "002a", "--timeout-ms", "3000"}, 1);
		assert(tagged.find("\"status\":\"UNSUPPORTED_COMMAND\"") != std::string::npos);
		assert(tagged.find("321CBA") == std::string::npos);
		assert(guid_calls == 0 && uart_arguments.empty() && pwm_calls == 0);
		return 0;
	}
#if defined(PRODTEST_CAN_EVK)
	if (argc > 1 && strcmp(argv[1], "can") == 0) {
		const auto text = invoke({"prodtest", "can", "start"}, 0);
		assert(text == "CAN echo: READY\nCAN mode: Classical\nBitrate: 1000000 bit/s\n");
		assert(can_arguments == std::vector<std::string>({"prodtest", "can", "start"}));
		assert(can_deadline == 0);
		const auto framed = invoke({"prodtest", "can", "start", "--request-id", "002a", "--timeout-ms", "3000"}, 0);
		assert(framed.find("\"status\":\"OK\"") != std::string::npos);
		assert(can_arguments == std::vector<std::string>({"prodtest", "can", "start"}));
		assert(can_deadline == fixture_now + 3000000);
		can_status = "OPERATION_FAILED";
		assert(invoke({"prodtest", "can", "stop"}, 1) == "CAN echo: READY\nCAN mode: Classical\nBitrate: 1000000 bit/s\n");
		const auto failed = invoke({"prodtest", "can", "stop", "--request-id", "002b", "--timeout-ms", "3000"}, 1);
		assert(failed.find("\"status\":\"OPERATION_FAILED\"") != std::string::npos);
		return 0;
	}
#endif
	if (argc > 1 && strcmp(argv[1], "uart") == 0) {
		const auto text = invoke({"prodtest", "uart", "status"}, 0);
		assert(text == "UART echo: stopped\nActive port: none\n");
		assert(uart_arguments == std::vector<std::string>({"prodtest", "uart", "status"}));
		assert(uart_deadline == 0);
		const auto framed = invoke({"prodtest", "uart", "start", "LPUART1", "--baud", "115200",
			"--request-id", "002a", "--timeout-ms", "3000"}, 0);
		assert(framed.find("\"status\":\"OK\"") != std::string::npos);
		assert(framed.find("\"id\":\"002a\"") != std::string::npos);
		assert(uart_arguments == std::vector<std::string>({"prodtest", "uart", "start", "LPUART1", "--baud", "115200"}));
		assert(uart_deadline == fixture_now + 3000000);
		uart_status = "OPERATION_FAILED";
		const auto failed = invoke({"prodtest", "uart", "stop", "--request-id", "002b", "--timeout-ms", "3000"}, 1);
		assert(failed.find("\"status\":\"OPERATION_FAILED\"") != std::string::npos);
		assert(failed.find("\"output\":null") != std::string::npos);
		uart_status = "OK";
		fixture_uart_duration = 3000000;
		const auto late = invoke({"prodtest", "uart", "start", "LPUART1", "--request-id", "002c", "--timeout-ms", "3000"}, 1);
		assert(late.find("\"status\":\"EXEC_TIMEOUT\"") != std::string::npos);
		assert(late.find("echo may be active or already stopped") != std::string::npos);
		return 0;
	}
	if (argc > 1 && strcmp(argv[1], "pwm-protocol") == 0) { return pwm_protocol_tests(); }
	if (argc > 1 && strcmp(argv[1], "pwm") == 0) { return pwm_tests(); }
	if (argc > 1) { return strcmp(argv[1], "diag") == 0 ? protocol_diagnostic_tests() : protocol_tests(); }
	char app[] = "prodtest", status[] = "status", extra[] = "extra", ver[] = "ver", exec[] = "exec";
	char *args[] = {app, status, extra, nullptr};
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	const std::string status_diagnostics = "prodtest status: " + stack_suffix.substr(2) + "\n";
#else
	const std::string status_diagnostics;
#endif
	assert(prodtest_main(2, args) == 1);
	assert(output == "sensor_accel    : not published\nsensor_gyro     : not published\n"
	       "sensor_mag      : not published\nsensor_baro     : not published\n" + status_diagnostics);
	output.clear();
	published[0][0] = true;
	published[1][2] = true;
	assert(prodtest_main(3, args) == 0);
	assert(output == "sensor_accel   0: device_id 0x12340000, age    1.500 ms\n"
	       "sensor_gyro    2: device_id 0x12340002, age    1.500 ms\n"
	       "sensor_mag      : not published\nsensor_baro     : not published\n" + status_diagnostics);
	assert(guid_calls == 0);
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(diagnostic_samples == 0); // status must not collect leak diagnostics
	assert(heap_samples == 0);
#endif
	args[1] = ver;
	assert(prodtest_main(3, args) == 1 && guid_calls == 0);
	args[1] = exec;
	assert(prodtest_main(2, args) == 1 && guid_calls == 0);
	args[1] = ver;
	output.clear();
	assert(prodtest_main(2, args) == 0 && guid_calls == 1);
	const std::string identity = std::string("PX4GUID: ") + FixtureGuid + "\n";
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(output == identity + "prodtest ver: OK, shell_tasks=1, "
	       "heap_free_bytes=123456, heap_largest_free_bytes=98765, "
	       "heap_used_start_bytes=1000, heap_used_end_bytes=1064, "
	       "heap_used_delta_bytes=64, heap_peak_used_bytes=2000" + stack_suffix + "\n");
	assert(diagnostic_samples == 1);
	assert(heap_samples == 2);
	// Elevated counts remain observations, not a new production verdict.
	fixture_shell_tasks = 51;
	output.clear();
	assert(prodtest_main(2, args) == 0);
	assert(output.find(", shell_tasks=51,") != std::string::npos);
#else
	assert(output == identity + "prodtest ver: OK\n");
#endif
	// Each invocation reads the API again, without spawning or retaining a child.
	const unsigned before = guid_calls;
	for (unsigned i = 0; i < 100; ++i) {
		output.clear();
		assert(prodtest_main(2, args) == 0);
		assert(output.compare(0, identity.size(), identity) == 0);
	}
	assert(guid_calls == before + 100);

#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	// Allocations and frees from concurrent work can yield either sign or zero.
	// Diagnostics must report the observation without changing the verdict.
	for (int delta : {0, -64, 128}) {
		fixture_heap_end = fixture_heap_start + delta;
		output.clear();
		assert(prodtest_main(2, args) == 0);
		assert(output.find("heap_used_delta_bytes=" + std::to_string(delta) + ",") != std::string::npos);
		assert(output.find("heap_peak_used_bytes=2000" + stack_suffix + "\n") != std::string::npos);
	}
#endif

	// Reject incomplete/malformed API results instead of printing an identity.
	for (GuidBehavior failure : {GuidBehavior::Negative, GuidBehavior::WrongLength,
		     GuidBehavior::ShortString, GuidBehavior::Unterminated}) {
		guid_behavior = failure;
		output.clear();
		assert(prodtest_main(2, args) == 1);
		assert(output.find("GUID_READ_FAILED") != std::string::npos);
		assert(output.find("PX4GUID:") == std::string::npos);
		assert(output.find("command_exit_code") == std::string::npos);
		assert(output.find("resources_released") == std::string::npos);
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
		assert(output.find(", shell_tasks=51,") != std::string::npos);
		assert(output.find("heap_used_delta_bytes=128,") != std::string::npos);
		assert(output.find("heap_peak_used_bytes=2000" + stack_suffix + "\n") != std::string::npos);
#else
		assert(output == "prodtest ver: GUID_READ_FAILED\n");
#endif
	}
#if defined(PRODTEST_LEAK_DIAGNOSTICS)
	assert(heap_samples == guid_calls * 2); // Exactly two snapshots on every path.
	assert(diagnostic_samples == guid_calls);
#ifdef CONFIG_STACK_COLORATION
	assert(stack_samples == guid_calls + 2); // Both status outcomes and every ver.
	// Zero headroom must never wrap to a huge unsigned value.
	guid_behavior = GuidBehavior::Valid;
	for (size_t used : {size_t(2048), size_t(2056)}) {
		fixture_stack_used = used;
		output.clear();
		assert(prodtest_main(2, args) == 0);
		assert(output.find("stack_used_bytes=" + std::to_string(used) + ", stack_free_bytes=0\n") != std::string::npos);
	}
	fixture_tcb_available = false;
	output.clear();
	assert(prodtest_main(2, args) == 0);
	assert(output.find(", stack_monitoring=unavailable\n") != std::string::npos);
#else
	assert(stack_samples == 0);
#endif
#endif
	puts("status/GUID: sensor text, direct reads, repeatability and API failures passed");
}
