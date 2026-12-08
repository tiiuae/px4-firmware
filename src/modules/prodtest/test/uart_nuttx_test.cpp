// Compile the actual NuttX task/descriptor adapter; intercept only OS calls.
#include "../uart_platform.hpp"
#include <px4_platform_common/tasks.h>
#include <assert.h>
#include <errno.h>
#include <signal.h>
#include <string.h>

static int spawn_error, kill_error, close_error, closes;
static int entry(int, char **) { return 0; }
int px4_task_spawn_cmd(const char *name, int scheduler, int priority, int stack, px4_main_t main, char *const argv[])
{
	assert(strcmp(name, "pt_uart_echo") == 0);
	assert(scheduler == SCHED_DEFAULT && priority == SCHED_PRIORITY_DEFAULT);
	assert(stack == 2048 && main == entry && argv == nullptr);
	if (spawn_error) { errno = spawn_error; return -1; }
	return 123;
}
extern "C" int __wrap_kill(pid_t task, int signal)
{
	assert(task == 123 && signal == 0);
	if (kill_error) { errno = kill_error; return -1; }
	return 0;
}
extern "C" int __wrap_close(int fd)
{
	assert(fd == closes++);
	if (close_error) { errno = close_error; return -1; }
	return 0;
}
int main()
{
	assert(prodtest::uart_spawn(entry) == 123);
	spawn_error = ENOMEM;
	assert(prodtest::uart_spawn(entry) == -ENOMEM);
	assert(!prodtest::uart_task_running(-1));
	assert(prodtest::uart_task_running(123));
	kill_error = EPERM;
	assert(prodtest::uart_task_running(123));
	kill_error = ESRCH;
	assert(!prodtest::uart_task_running(123));
	assert(prodtest::uart_detach_stdio() == 0 && closes == 3);
	closes = 0;
	close_error = EBADF;
	assert(prodtest::uart_detach_stdio() == 0 && closes == 3);
	closes = 0;
	close_error = EIO;
	assert(prodtest::uart_detach_stdio() == -EIO && closes == 3);
}
