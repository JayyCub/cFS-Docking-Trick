/* SPDX-License-Identifier: Apache-2.0 */
/*
** Stubs for the functions of nav_filter.c, used when nav.c is the unit under
** test (nav.c calls the estimation core; the core is tested on its own in
** nav_filter_tests.c).
*/

#include "nav_filter.h"
#include "utgenstub.h"

void NAV_QuatMul(const float a[4], const float b[4], float out[4])
{
    UT_GenStub_AddParam(NAV_QuatMul, const float *, a);
    UT_GenStub_AddParam(NAV_QuatMul, const float *, b);
    UT_GenStub_AddParam(NAV_QuatMul, float *, out);

    UT_GenStub_Execute(NAV_QuatMul, Basic, NULL);
}

bool NAV_QuatNormalize(float q[4], float tolerance)
{
    UT_GenStub_SetupReturnBuffer(NAV_QuatNormalize, bool);

    UT_GenStub_AddParam(NAV_QuatNormalize, float *, q);
    UT_GenStub_AddParam(NAV_QuatNormalize, float, tolerance);

    UT_GenStub_Execute(NAV_QuatNormalize, Basic, NULL);

    return UT_GenStub_GetReturnValue(NAV_QuatNormalize, bool);
}

/* Returns NULL (table OK) unless a test installs a handler that returns a reason string */
const char *NAV_CheckConfig(const NAV_CfgTbl_t *Cfg)
{
    UT_GenStub_SetupReturnBuffer(NAV_CheckConfig, const char *);

    UT_GenStub_AddParam(NAV_CheckConfig, const NAV_CfgTbl_t *, Cfg);

    UT_GenStub_Execute(NAV_CheckConfig, Basic, NULL);

    return UT_GenStub_GetReturnValue(NAV_CheckConfig, const char *);
}

void NAV_Reset(NAV_State_t *S)
{
    UT_GenStub_AddParam(NAV_Reset, NAV_State_t *, S);

    UT_GenStub_Execute(NAV_Reset, Basic, NULL);
}

void NAV_ResetFilter(NAV_State_t *S)
{
    UT_GenStub_AddParam(NAV_ResetFilter, NAV_State_t *, S);

    UT_GenStub_Execute(NAV_ResetFilter, Basic, NULL);
}

void NAV_Step(NAV_State_t *S, const NAV_CfgTbl_t *Cfg, const SIMLINK_SimState_t *In, NAV_Output_t *Out)
{
    UT_GenStub_AddParam(NAV_Step, NAV_State_t *, S);
    UT_GenStub_AddParam(NAV_Step, const NAV_CfgTbl_t *, Cfg);
    UT_GenStub_AddParam(NAV_Step, const SIMLINK_SimState_t *, In);
    UT_GenStub_AddParam(NAV_Step, NAV_Output_t *, Out);

    UT_GenStub_Execute(NAV_Step, Basic, NULL);
}
