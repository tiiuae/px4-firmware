// Compile the real NuttX MAVLink shell launcher. The spawn adapter models
// CONFIG_FDCLONE_STDIO=y by excluding all descriptors above fd 2. The suite
// checks that this policy is selected in the actual prodtest board defconfig.
#include <assert.h>
#include <chrono>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
static pid_t shell_pid;
static bool fail_spawn;
int test_printf(const char *, ...) { return 0; }
int sched_lock() { return 0; }
int sched_unlock() { return 0; }
int px4_exec(const char *app, char *const *argv, const char *path, int flags)
{
	assert(strcmp(app, "mavlink_shell") == 0);
	assert(argv == nullptr && path == nullptr && flags == 0);
	if (fail_spawn) { errno = ENOMEM; return -1; }
	char exe[] = "/proc/self/exe";
	char helper[] = "--shell-helper";
	char *args[] = {exe, helper, nullptr};
	posix_spawn_file_actions_t actions;
	assert(posix_spawn_file_actions_init(&actions) == 0);
#if defined(PRODTEST_TEST_FDCLONE_STDIO)
	DIR *dir = opendir("/proc/self/fd");
	assert(dir);
	while (auto *entry = readdir(dir)) {
		if (entry->d_name[0] == '.') { continue; }
		const int fd = atoi(entry->d_name);
		if (fd > 2 && fd != dirfd(dir)) {
			assert(posix_spawn_file_actions_addclose(&actions, fd) == 0);
		}
	}
	closedir(dir);
#endif
	int ret = posix_spawn(&shell_pid, exe, &actions, nullptr, args, environ);
	assert(posix_spawn_file_actions_destroy(&actions) == 0);
	if (ret != 0) { errno = ret; return -1; }
	return shell_pid;
}
#include "../../mavlink/mavlink_shell.cpp"

static unsigned descriptors()
{
	DIR *dir = opendir("/proc/self/fd");
	assert(dir);
	unsigned count = 0;
	while (auto *entry = readdir(dir)) {
		if (entry->d_name[0] != '.') { ++count; }
	}
	closedir(dir);
	return count;
}
int main(int argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "--shell-helper") == 0) {
		// Only standard descriptors plus this counter's directory fd may exist.
		if (descriptors() != 4) { return 3; }
		if (::write(1, "ready\n", 6) != 6) { return 2; }
		char buffer[128];
		while (::read(0, buffer, sizeof(buffer)) > 0) {}
		return 0;
	}

	const unsigned baseline = descriptors();
	fail_spawn = true;
	{
		MavlinkShell shell;
		assert(shell.start() < 0);
	}
	assert(descriptors() == baseline);
	fail_spawn = false;
	for (unsigned i = 0; i < 100; ++i) {
		{
			MavlinkShell shell;
			assert(shell.start() == 0);
			const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
			while (shell.available() < 6 && std::chrono::steady_clock::now() < deadline) { usleep(1000); }
			assert(shell.available() >= 6);
			uint8_t output[6];
			assert(shell.read(output, sizeof(output)) == sizeof(output));
			assert(memcmp(output, "ready\n", sizeof(output)) == 0);
		} // Closing the host's pipe writer must cause shell EOF and exit.
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		int status = 0;
		pid_t waited;
		do {
			waited = waitpid(shell_pid, &status, WNOHANG);
			if (waited != 0) { break; }
			usleep(1000);
		} while (std::chrono::steady_clock::now() < deadline);
		if (waited == 0) {
			kill(shell_pid, SIGKILL);
			waitpid(shell_pid, &status, 0);
			fprintf(stderr, "shell remained alive after disconnect on iteration %u\n", i + 1);
			return 1;
		}
		assert(waited == shell_pid && WIFEXITED(status) && WEXITSTATUS(status) == 0);
		assert(descriptors() == baseline);
	}
	puts("shell lifecycle: 100 reconnects, EOF exits and stable descriptor count passed");
}
