/* SPDX-License-Identifier: Apache-2.0 */
/*
** SC RTS 004 — FDIR re-arm
**
** Overrides apps/sc/fsw/tables/sc_rts004.c. When an LC actionpoint fires it
** goes PASSIVE, so the same fault can't restart its RTS every sample — and a
** second occurrence would go unanswered. After recovering (link back, GO
** sent), the operator starts this RTS (SC START_RTS 4, "Re-arm FDIR" on the
** ground console) to set every defined actionpoint ACTIVE again, then the
** monitor-only AP 6 (table checksum) back to PASSIVE. An AP whose
** condition is still true fires again on its next sample, which is the point.
*/

#include "cfe.h"
#include "cfe_tbl_filedef.h"

#include "sc_tbldefs.h"
#include "sc_platform_cfg.h"
#include "sc_msgdefs.h"
#include "sc_msgids.h"
#include "sc_msg.h"
#include "lc_msgids.h"
#include "lc_msg.h"
#include "dock_fdir.h"

typedef struct
{
    SC_RtsEntryHeader_t hdr1;
    LC_SetAPStateCmd_t  cmd1;
    SC_RtsEntryHeader_t hdr2;
    LC_SetAPStateCmd_t  cmd2;
} SC_RtsStruct004_t;

typedef union
{
    SC_RtsStruct004_t rts;
    uint16            buf[SC_RTS_BUFF_SIZE];
} SC_RtsTable004_t;

#define SC_MEMBER_SIZE(member) (sizeof(((SC_RtsStruct004_t *)0)->member))

SC_RtsTable004_t SC_Rts004 = {
    /* 1: every defined actionpoint -> ACTIVE */
    .rts.hdr1.WakeupCount = 0,
    .rts.cmd1 = {CFE_MSG_CMD_HDR_INIT(LC_CMD_MID, SC_MEMBER_SIZE(cmd1), LC_SET_AP_STATE_CC,
                                      DOCK_CKSUM(LC_CMD_MID, SC_MEMBER_SIZE(cmd1), LC_SET_AP_STATE_CC,
                                                 DOCK_U16_XOR(LC_ALL_ACTIONPOINTS) ^
                                                     DOCK_U16_XOR(LC_APSTATE_ACTIVE)))},
    .rts.cmd1.Payload.APNumber   = LC_ALL_ACTIONPOINTS,
    .rts.cmd1.Payload.NewAPState = LC_APSTATE_ACTIVE,

    /* 2: AP 6 (table checksum miscompare) back to monitor-only */
    .rts.hdr2.WakeupCount = 0,
    .rts.cmd2 = {CFE_MSG_CMD_HDR_INIT(LC_CMD_MID, SC_MEMBER_SIZE(cmd2), LC_SET_AP_STATE_CC,
                                      DOCK_CKSUM(LC_CMD_MID, SC_MEMBER_SIZE(cmd2), LC_SET_AP_STATE_CC,
                                                 DOCK_U16_XOR(DOCK_AP_TABLE_CHECKSUM) ^
                                                     DOCK_U16_XOR(LC_APSTATE_PASSIVE)))},
    .rts.cmd2.Payload.APNumber   = DOCK_AP_TABLE_CHECKSUM,
    .rts.cmd2.Payload.NewAPState = LC_APSTATE_PASSIVE,
};

CFE_TBL_FILEDEF(SC_Rts004, SC.RTS_TBL004, Dock FDIR re-arm LC APs, sc_rts004.tbl)
