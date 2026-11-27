// Compile the real CLI against deterministic topic samples. Preserve the
// existing text and exit behavior, including accepting trailing status args.
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/board_common.h>
static std::string output;
bool published[4][4] {};
static unsigned guid_calls;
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
	assert(heap_samples % 2 == 1); // Entry sampling must precede the operation.
#endif
	++guid_calls;

	if (guid_behavior == GuidBehavior::Negative) { return -1; }
	memcpy(buffer, FixtureGuid, sizeof(FixtureGuid));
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
	assert(entry ? heap_samples == guid_calls * 2 + 1 : heap_samples == guid_calls * 2);

	if (!entry && guid_behavior == GuidBehavior::Valid) {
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
	if (strncmp(format, "prodtest ver:", sizeof("prodtest ver:") - 1) == 0) {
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
uint64_t hrt_absolute_time() { return 1001500; }
#include "../prodtest_main.cpp"
int main()
{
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
