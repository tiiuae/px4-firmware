// Exercise the actual service with a controlled CAN transport and independent
// worker lifetime. No extra production firmware commands or helpers are exposed.
#include "../can.hpp"
#include "../can_platform.hpp"
#include <assert.h>
#include <atomic>
#include <chrono>
#include <deque>
#include <errno.h>
#include <mutex>
#include <string.h>
#include <string>
#include <thread>
#include <vector>

static std::atomic<bool> alive {false}, fail_io {false}, stall {false};
static bool fail_open, fail_close;
static unsigned spawns, closes;
static std::thread worker;
static std::mutex queue_mutex;
static std::deque<prodtest::CanFrame> input[2], output[2];

uint64_t hrt_absolute_time()
{
	return std::chrono::duration_cast<std::chrono::microseconds>(
		       std::chrono::steady_clock::now().time_since_epoch()).count();
}
int prodtest::can_spawn(int (*entry)(int, char **))
{
	assert(!alive);
	if (worker.joinable()) { worker.join(); }
	++spawns;
	alive = true;
	worker = std::thread([entry]() { entry(0, nullptr); alive = false; });
	return 123;
}
bool prodtest::can_task_running(int task) { return task >= 0 && alive; }
int prodtest::can_detach_stdio() { return 0; }
int prodtest::can_open(unsigned bitrate) { assert(bitrate == 1000000); return fail_open ? -EIO : 0; }
int prodtest::can_receive(unsigned slot, CanFrame &frame)
{
	if (fail_io) { return -EIO; }
	std::lock_guard<std::mutex> lock(queue_mutex);
	if (input[slot].empty()) { return 0; }
	frame = input[slot].front(); input[slot].pop_front(); return 1;
}
int prodtest::can_send(unsigned slot, const CanFrame &frame)
{
	if (stall) { return -EAGAIN; }
	std::lock_guard<std::mutex> lock(queue_mutex);
	output[slot].push_back(frame); return 0;
}
int prodtest::can_close() { ++closes; return fail_close ? -EIO : 0; }

static prodtest::CanReply command(std::initializer_list<const char *> args)
{
	std::vector<std::string> storage {"prodtest", "can"};
	for (const char *arg : args) { storage.emplace_back(arg); }
	std::vector<char *> argv;
	for (auto &arg : storage) { argv.push_back(&arg[0]); }
	return prodtest::can_request(argv.size(), argv.data());
}

template<typename Predicate> static void wait_for(Predicate predicate)
{
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
	while (!predicate()) {
		assert(std::chrono::steady_clock::now() < deadline);
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}

int main(int argc, char **)
{
	assert(std::string(command({"stop"}).status) == "OK");
	fail_open = true;
	assert(std::string(command({"start"}).status) == "OPERATION_FAILED");
	wait_for([] { return !alive; });
	assert(closes == 1); // Partial startup still cleaned up.
	fail_open = false;
	const auto started = command({"start"});
	assert(std::string(started.status) == "OK");
	assert(std::string(started.text).find("CAN mode: Classical\nBitrate: 1000000 bit/s") != std::string::npos);
	assert(std::string(started.text).find("Profile:") == std::string::npos);
	const unsigned before = spawns;
	assert(std::string(command({"start"}).status) == "OK");
	assert(std::string(command({"start", "1"}).status) == "INVALID_COMMAND");
	assert(std::string(command({"start", "999"}).status) == "INVALID_COMMAND");
	assert(std::string(command({"stop", "1"}).status) == "INVALID_COMMAND");
	assert(std::string(command({"status"}).status) == "INVALID_COMMAND");
	assert(std::string(command({}).status) == "INVALID_COMMAND");
	assert(spawns == before && alive); // Invalid arguments cannot disrupt a session.
	{
		std::lock_guard<std::mutex> lock(queue_mutex);
		for (unsigned slot = 0; slot < 2; ++slot) {
			// These must not get echoed, including RTR/extended flags.
			for (uint32_t id : {0x601u, 0x603u, 0x40000600u, 0x80000600u}) {
				input[slot].push_back({id, 8, {}});
			}
			input[slot].push_back({0x600, 9, {}});
			input[slot].push_back({0x600, 0, {}});
			input[slot].push_back({0x600, 8, {0, 1, 2, 3, 0x55, 0xaa, 0xff, 0}});
		}
	}
	wait_for([] {
		std::lock_guard<std::mutex> lock(queue_mutex);
		return output[0].size() == 2 && output[1].size() == 2;
	});
	{
		std::lock_guard<std::mutex> lock(queue_mutex);
		for (unsigned slot = 0; slot < 2; ++slot) {
			assert(output[slot][0].id == (slot ? 0x603 : 0x601));
			assert(output[slot][0].length == 0);
			assert(output[slot][1].length == 8 && output[slot][1].data[6] == 0xff);
			const uint8_t expected[8] {0, 1, 2, 3, 0x55, 0xaa, 0xff, 0};
			assert(memcmp(output[slot][1].data, expected, sizeof(expected)) == 0);
		}
	}
	fail_close = argc > 1; // Separate process: cleanup failures remain latched.
	const auto stopped = command({"stop"});
	assert(std::string(stopped.status) == (fail_close ? "OPERATION_FAILED" : "OK"));
	assert(std::string(stopped.text).find("CAN1 RX: 2 TX: 2") != std::string::npos);
	assert(!alive);
	if (fail_close) {
		assert(std::string(command({"start"}).status) == "OPERATION_FAILED");
		assert(spawns == before);
	} else {
		assert(std::string(command({"start"}).status) == "OK");
		fail_io = true;
		wait_for([] { return !alive; });
		assert(std::string(command({"stop"}).status) == "OPERATION_FAILED");
		fail_io = false;
		assert(std::string(command({"start"}).status) == "OK");
		stall = true;
		{
			std::lock_guard<std::mutex> lock(queue_mutex);
			input[0].push_back({0x600, 1, {1}});
		}
		wait_for([] { return !alive; });
		assert(std::string(command({"stop"}).text).find("I/O errno: " + std::to_string(ETIMEDOUT)) != std::string::npos);
	}
	if (worker.joinable()) { worker.join(); }
}
