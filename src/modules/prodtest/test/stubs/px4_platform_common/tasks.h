#pragma once
// Subset of platforms/common/include/px4_platform_common/tasks.h used here.
#include <sched.h>
#define SCHED_DEFAULT SCHED_FIFO
#define SCHED_PRIORITY_DEFAULT 100
int px4_exec(const char *, char *const *, const char *, int);
using px4_task_t = int;
using px4_main_t = int (*)(int, char *[]);
px4_task_t px4_task_spawn_cmd(const char *, int, int, int, px4_main_t, char *const []);
