#pragma once
#include <stdlib.h>
#define LWIP_PLATFORM_DIAG(x) ((void)0)
#define LWIP_PLATFORM_ASSERT(x) __builtin_trap()
#define LWIP_ERRNO_INCLUDE <errno.h>
