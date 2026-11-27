#pragma once
// Only the unchanged MAVLink shell launcher needs a task in these host tests.
int px4_exec(const char *, char *const *, const char *, int);
using px4_task_t = int;
