/*
 * stub/cmsis_compiler.h - Minimal ARM compiler intrinsic stand-in for host PC.
 *
 * Purpose:
 *   CMSIS-DSP C sources include `cmsis_compiler.h` for ARMCC/GCC/Clang target
 *   qualifier macros. Providing these lightweight GCC/Clang equivalents lets
 *   `make test-cmsis` compile real CMSIS-DSP transform files natively on macOS/Linux.
 */
#ifndef STUB_CMSIS_COMPILER_H
#define STUB_CMSIS_COMPILER_H
#include <stdint.h>
#include <string.h>

/* Standard GCC/Clang attribute mappings replacing ARM CMSIS macros. */
#define __STATIC_INLINE        static inline
#define __STATIC_FORCEINLINE   static inline
#define __ALIGNED(x)           __attribute__((aligned(x)))
#define __WEAK                 __attribute__((weak))
#define __PACKED               __attribute__((packed))
#define __NO_RETURN            __attribute__((noreturn))
#define __RESTRICT             __restrict
#define __USED                 __attribute__((used))
#define __COMPILER_BARRIER()   __asm volatile("" ::: "memory")
#endif
