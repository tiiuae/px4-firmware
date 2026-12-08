/* Copyright (c) 2026 Technology Innovation Institute. All rights reserved. */

/**
 * @file uart_nuttx.cpp
 * NuttX task-lifetime and descriptor handling for the UART echo service.
 *
 * uart.cpp owns echo behavior, UART settings and shared session state. This
 * adapter gives its worker a separate task/descriptor group, releases inherited
 * shell connections, and lets control commands check that the worker has exited.
 */
#include "uart_platform.hpp"

#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/tasks.h>

namespace prodtest
{
/**
 * Launch the echo worker independently of the short-lived prodtest command.
 *
 * A NuttX task has its own descriptor group, so the worker can close inherited
 * shell descriptors without closing the caller's copies. It can also continue
 * echoing after the start command returns or its shell disconnects. The worker
 * must call uart_detach_stdio() before opening the test UART.
 *
 * @param entry Worker entry point; receives no application arguments.
 * @return Task ID on successful launch, otherwise a negative errno value.
 *         Launch success does not mean the UART is ready: uart.cpp waits for
 *         the worker to publish initialization success or failure separately.
 */
int uart_spawn(int (*entry)(int, char **))
{
	const int task = px4_task_spawn_cmd("pt_uart_echo", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 2048, entry, nullptr);
	return task < 0 ? -(errno ? errno : EIO) : task;
}

/**
 * Probe whether the tracked worker still exists, without sending it a signal.
 *
 * kill(task, 0) is an existence/permission check. Only ESRCH establishes that
 * the task is gone; other errors are treated as still running so stop cannot
 * report success on an uncertain result. uart.cpp also checks the worker's
 * cleanup state: task disappearance alone does not prove UART restoration.
 * This does not wait for, reap or delete the task.
 *
 * @param task Worker task ID returned by uart_spawn(), or a negative sentinel.
 * @return False for a negative ID or ESRCH; true if present or uncertain.
 */
bool uart_task_running(int task)
{
	return task >= 0 && (kill(task, 0) == 0 || errno != ESRCH);
}

/**
 * Drop the worker's inherited shell input/output/error descriptors (0, 1, 2).
 *
 * Call only from the new worker, before opening its UART. With the production
 * board's CONFIG_FDCLONE_STDIO policy these are the inherited descriptors;
 * retaining a MAVLink shell pipe writer would prevent normal disconnect cleanup.
 * Closing them in the caller's task group would instead break the control shell.
 *
 * Descriptors are not replaced with /dev/null. The UART open may therefore reuse
 * fd 0; the echo worker must accept that and must not use stdio afterward. Its
 * status/errors are communicated through shared session state, not printf/logging.
 * All three closes are attempted; already-closed descriptors are harmless.
 *
 * @return Zero if all descriptors were closed or already absent, otherwise the
 *         first negative errno. The worker must abort UART startup on failure.
 */
int uart_detach_stdio()
{
	int error = 0;

	for (int fd = 0; fd <= 2; ++fd) {
		if (close(fd) < 0 && errno != EBADF && error == 0) { error = -errno; }
	}

	return error;
}
}
