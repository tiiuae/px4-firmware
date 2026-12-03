#pragma once
int test_printf(const char *, ...) __attribute__((format(printf, 1, 2)));
#define PX4_INFO_RAW test_printf
#define __EXPORT
#define PX4_INFO test_printf
#define PX4_ERR test_printf
