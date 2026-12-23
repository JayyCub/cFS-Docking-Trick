/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The app's global data, defined in rcs.c. The allocator test links rcs_alloc.c
 * alone, so it takes the definition from here (the shared test utilities refer to it).
 */
#include "rcs.h"

RCS_Data_t RCS_Data;
