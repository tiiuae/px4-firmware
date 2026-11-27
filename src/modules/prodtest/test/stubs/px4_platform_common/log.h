#pragma once
int test_printf(const char *, ...);
#define PX4_INFO_RAW test_printf
#define __EXPORT
#define PX4_INFO test_printf
#define PX4_ERR test_printf
