/* SPDX-License-Identifier: Apache-2.0 */
/*
** SC RTS 001 — docking mission power-on sequence
**
** Overrides apps/sc/fsw/tables/sc_rts001.c. SC starts RTS 1 automatically on
** a power-on reset (RTS_ID_AUTO_POWER_ON), so this is the "bring FDIR up"
** sequence every boot runs:
**   1. LC -> ACTIVE. LC powers on DISABLED (LC_STATE_POWER_ON_RESET); until
**      this command it evaluates nothing and requests no RTSs.
**   2. Enable the fault-response RTSs 2-4. SC loads every RTS disabled; LC's
**      start request for a disabled RTS is rejected, so without this step the
**      actionpoints would fire into nothing.
**   3-5. Bring up the GNC-internals memory dwell (md_dw01.c): load the table
**      file, have MD validate it, and activate it 3 s later. MD reads its dwell
**      tables from file at boot but only takes their contents into service on
**      a table update, so a dwell enabled in the boot image does not run until
**      it is loaded like this. Activation requires a validated buffer, and MD
**      validates on its next wakeup (1 Hz).
**
** Checksums: SC validates each command's checksum before sending it (header
** update is off), so they are computed at compile time (DOCK_CKSUM,
** dock_fdir.h).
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
#include "cfe_tbl_msg.h"
#include "cfe_tbl_msgids.h"
#include "cfe_tbl_fcncodes.h"
#include "dock_fdir.h"

typedef struct
{
    SC_RtsEntryHeader_t  hdr1;
    LC_SetLCStateCmd_t   cmd1;
    SC_RtsEntryHeader_t  hdr2;
    SC_EnableRtsGrpCmd_t cmd2;
    SC_RtsEntryHeader_t    hdr3;
    CFE_TBL_LoadCmd_t      cmd3;
    SC_RtsEntryHeader_t    hdr4;
    CFE_TBL_ValidateCmd_t  cmd4;
    SC_RtsEntryHeader_t    hdr5;
    CFE_TBL_ActivateCmd_t  cmd5;
} SC_RtsStruct001_t;

typedef union
{
    SC_RtsStruct001_t rts;
    uint16            buf[SC_RTS_BUFF_SIZE];
} SC_RtsTable001_t;

#define SC_MEMBER_SIZE(member) (sizeof(((SC_RtsStruct001_t *)0)->member))

#define RTS1_LC_STATE   LC_STATE_ACTIVE
#define RTS1_FIRST_RTS  DOCK_RTS_ABORT /* fault-response RTSs 2..4 */
#define RTS1_LAST_RTS   DOCK_RTS_REARM

/* Memory dwell bring-up. A string payload's checksum term is the XOR of its
** bytes; tests/ground/test_fsw_parity.py recomputes both. */
#define RTS1_MD_DWELL_FILE      "/cf/md_dw01.tbl"
#define RTS1_MD_DWELL_TABLE     "MD.DWELL_TABLE1"
#define RTS1_XOR_MD_DWELL_FILE  0x15
#define RTS1_XOR_MD_DWELL_TABLE 0x41
#define RTS1_MD_ACTIVATE_DELAY  3 /* s: MD validates on its next 1 Hz wakeup */

SC_RtsTable001_t SC_Rts001 = {
    /* 1: LC active */
    .rts.hdr1.WakeupCount = 0,
    .rts.cmd1 = {CFE_MSG_CMD_HDR_INIT(LC_CMD_MID, SC_MEMBER_SIZE(cmd1), LC_SET_LC_STATE_CC,
                                      DOCK_CKSUM(LC_CMD_MID, SC_MEMBER_SIZE(cmd1), LC_SET_LC_STATE_CC,
                                                 DOCK_U16_XOR(RTS1_LC_STATE)))},
    .rts.cmd1.Payload.NewLCState = RTS1_LC_STATE,

    /* 2: enable fault-response RTSs 2..4 */
    .rts.hdr2.WakeupCount = 0,
    .rts.cmd2 = {CFE_MSG_CMD_HDR_INIT(SC_CMD_MID, SC_MEMBER_SIZE(cmd2), SC_ENABLE_RTS_GRP_CC,
                                      DOCK_CKSUM(SC_CMD_MID, SC_MEMBER_SIZE(cmd2), SC_ENABLE_RTS_GRP_CC,
                                                 DOCK_U16_XOR(RTS1_FIRST_RTS) ^ DOCK_U16_XOR(RTS1_LAST_RTS)))},
    .rts.cmd2.Payload.FirstRtsNum = SC_RTS_NUM_INITIALIZER(RTS1_FIRST_RTS),
    .rts.cmd2.Payload.LastRtsNum  = SC_RTS_NUM_INITIALIZER(RTS1_LAST_RTS),

    /* 3: load the GNC-internals dwell table into its inactive buffer */
    .rts.hdr3.WakeupCount = 0,
    .rts.cmd3 = {CFE_MSG_CMD_HDR_INIT(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd3), CFE_TBL_LOAD_CC,
                                      DOCK_CKSUM(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd3), CFE_TBL_LOAD_CC,
                                                 RTS1_XOR_MD_DWELL_FILE))},
    .rts.cmd3.Payload.LoadFilename = RTS1_MD_DWELL_FILE,

    /* 4: have MD validate it */
    .rts.hdr4.WakeupCount = 0,
    .rts.cmd4 = {CFE_MSG_CMD_HDR_INIT(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd4), CFE_TBL_VALIDATE_CC,
                                      DOCK_CKSUM(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd4), CFE_TBL_VALIDATE_CC,
                                                 DOCK_U16_XOR(CFE_TBL_BufferSelect_INACTIVE) ^
                                                     RTS1_XOR_MD_DWELL_TABLE))},
    .rts.cmd4.Payload.ActiveTableFlag = CFE_TBL_BufferSelect_INACTIVE,
    .rts.cmd4.Payload.TableName       = RTS1_MD_DWELL_TABLE,

    /* 5: activate it; MD copies it in and, as the table is ENABLED, starts the dwell */
    .rts.hdr5.WakeupCount = RTS1_MD_ACTIVATE_DELAY,
    .rts.cmd5 = {CFE_MSG_CMD_HDR_INIT(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd5), CFE_TBL_ACTIVATE_CC,
                                      DOCK_CKSUM(CFE_TBL_CMD_MID, SC_MEMBER_SIZE(cmd5), CFE_TBL_ACTIVATE_CC,
                                                 RTS1_XOR_MD_DWELL_TABLE))},
    .rts.cmd5.Payload.TableName = RTS1_MD_DWELL_TABLE,
};

/* The RTS must fit SC's buffer */
CompileTimeAssert(sizeof(SC_RtsStruct001_t) <= sizeof(((SC_RtsTable001_t *)0)->buf), SC_Rts001TooLarge);

CFE_TBL_FILEDEF(SC_Rts001, SC.RTS_TBL001, Dock power-on FDIR bring-up, sc_rts001.tbl)
