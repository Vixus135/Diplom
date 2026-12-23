#ifndef TEST_PLCTYPES_H
#define TEST_PLCTYPES_H
/* Host-only mock; not B&R ABI. Pointer-valued UDINT widened for 64-bit PC. */
#include <stdint.h>
typedef uint8_t BOOL, USINT;
typedef uint16_t UINT;
typedef uintptr_t UDINT;
typedef int32_t DINT;
#define _INIT
#define _CYCLIC
#define _EXIT
#define ERR_FUB_BUSY 65535u
#define ERR_FUB_ENABLE_FALSE 65534u
#endif
