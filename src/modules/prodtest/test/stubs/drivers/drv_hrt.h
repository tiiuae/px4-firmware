#pragma once
#include <stdint.h>
uint64_t hrt_absolute_time();
inline uint64_t hrt_elapsed_time(const uint64_t *then) { return hrt_absolute_time() - *then; }
