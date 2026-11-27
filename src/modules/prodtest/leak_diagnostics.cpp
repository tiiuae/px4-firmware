/****************************************************************************
 * Copyright (c) 2026 Technology Innovation Institute. All rights reserved.
 ****************************************************************************/
#include "leak_diagnostics.hpp"

#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <inttypes.h>
#include <malloc.h>
#include <string.h>
#include <unistd.h>
#include <px4_platform_common/log.h>

namespace prodtest
{
static constexpr char ShellTaskName[] = "mavlink_shell";
static_assert(CONFIG_TASK_NAME_SIZE >= sizeof(ShellTaskName) - 1,
	      "Leak diagnostics require untruncated shell task names");

static void count_shell_tasks(struct tcb_s *tcb, void *arg)
{
	// The scheduler invokes this callback in a critical section. Only
	// inspect the TCB and update the stack counter here: no printing or heap access.
	if ((tcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_TASK
	    && strcmp(tcb->name, ShellTaskName) == 0) {
		++*static_cast<unsigned *>(arg);
	}
}

HeapSnapshot sample_heap()
{
	const struct mallinfo memory = mallinfo();
	return {memory.uordblks, memory.fordblks, memory.mxordblk, memory.usmblks};
}

void print_stack_diagnostics(const char *separator)
{
#ifdef CONFIG_STACK_COLORATION
	// This is our own live task: its TCB/stack cannot disappear during sampling.
	const auto tcb = nxsched_get_tcb(getpid());

	if (tcb != nullptr) {
		const size_t size = tcb->adj_stack_size;
		const size_t used = up_check_tcbstack(tcb);
		// Saturate if the estimate reaches/exceeds the allocated stack.
		const size_t free = used < size ? size - used : 0;
		PX4_INFO_RAW("%sstack_size_bytes=%zu, stack_used_bytes=%zu, stack_free_bytes=%zu",
			     separator, size, used, free);
		return;
	}

#endif
	PX4_INFO_RAW("%sstack_monitoring=unavailable", separator);
}

void print_leak_diagnostics(const HeapSnapshot &entry, const HeapSnapshot &exit)
{
	unsigned shell_tasks = 0;
	nxsched_foreach(count_shell_tasks, &shell_tasks);
	// Snapshots were taken outside the scheduler callback, before reporting.
	// Use signed arithmetic: concurrent frees can produce a negative delta.
	const int64_t delta = static_cast<int64_t>(exit.used_bytes) - entry.used_bytes;
	// px4_log_raw() bounds each formatted write to log_message_s::text.
	// Keep writes short while retaining one physical result line.
	PX4_INFO_RAW(", shell_tasks=%u, heap_free_bytes=%d, heap_largest_free_bytes=%d",
		     shell_tasks, exit.free_bytes, exit.largest_free_bytes);
	PX4_INFO_RAW(", heap_used_start_bytes=%d, heap_used_end_bytes=%d",
		     entry.used_bytes, exit.used_bytes);
	PX4_INFO_RAW(", heap_used_delta_bytes=%" PRId64
		     ", heap_peak_used_bytes=%d",
		     delta, exit.peak_used_bytes);
}
}
