/* SPDX-License-Identifier: Apache-2.0 */
/*
** GNC_APP unit tests (NASA UT-Assert). One test runner covers gnc_app.c; the
** tests live in the gnc_app_*_tests.c files next to this one, each registering
** its group from here. They drive the public entry points only
** (GNC_APP_Main, _Init, _ProcessSimState, _ProcessNavSolution,
** _ProcessThrusterCmd, _SendHk, _ProcessCmd, GNC_CheckParams,
** GNC_APP_PublishCommand) and read GNC's output from the Software Bus stub.
*/
#include "gnc_app_test_utils.h"

void UtTest_Setup(void)
{
    GNC_T_AddInitTests();
    GNC_T_AddParamTests();
    GNC_T_AddPhaseTests();
    GNC_T_AddControlTests();
    GNC_T_AddMonitorTests();
    GNC_T_AddCommandTests();
    GNC_T_AddUndockTests();
}
