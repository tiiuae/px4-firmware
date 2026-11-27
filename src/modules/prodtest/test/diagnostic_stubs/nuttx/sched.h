#pragma once
#include <nuttx/config.h>
#include <stdint.h>
#include <stddef.h>
#include <sys/types.h>
// Minimal fields and type flags used by the real leak diagnostic collector.
#define TCB_FLAG_TTYPE_MASK 3
#define TCB_FLAG_TTYPE_TASK 0
#define TCB_FLAG_TTYPE_PTHREAD 1
#define TCB_FLAG_TTYPE_KERNEL 2
struct tcb_s { uint32_t flags; char name[CONFIG_TASK_NAME_SIZE + 1]; size_t adj_stack_size = 0; };
using nxsched_foreach_t = void (*)(struct tcb_s *, void *);
void nxsched_foreach(nxsched_foreach_t handler, void *arg);
struct tcb_s *nxsched_get_tcb(pid_t pid);
