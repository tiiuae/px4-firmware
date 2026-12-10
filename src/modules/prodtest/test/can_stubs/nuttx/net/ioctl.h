#pragma once
// Only names used by can_nuttx.cpp; ioctl is intercepted by the fixture.
#include <sys/ioctl.h>
#undef SIOCGIFINDEX
#undef SIOCGIFFLAGS
#undef SIOCSIFFLAGS
// NuttX _SIOCBASE = 0x0700 (include/nuttx/fs/ioctl.h).
#define SIOCGIFINDEX 0x072b
#define SIOCGIFFLAGS 0x071b
#define SIOCSIFFLAGS 0x071c
#define SIOCGCANBITRATE 0x072c
#define SIOCGCANERRORS 0x0745
