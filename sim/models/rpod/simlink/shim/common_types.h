/* SPDX-License-Identifier: Apache-2.0 */
/*
** Minimal stand-in for OSAL's common_types.h so the Trick sim can compile the
** cFS SimLink ICD header (fsw/apps/sim_io/fsw/inc/simlink_icd.h) unchanged.
** Only the fixed-width integer names the ICD uses are provided.
*/
#ifndef RPOD_SHIM_COMMON_TYPES_H
#define RPOD_SHIM_COMMON_TYPES_H

#include <stdint.h>

typedef uint8_t  uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef int8_t   int8;
typedef int16_t  int16;
typedef int32_t  int32;

/* Same definition as OSAL: a negative array size fails the build. */
#define CompileTimeAssert(Condition, Message) typedef char Message[(Condition) ? 1 : -1]

#endif
