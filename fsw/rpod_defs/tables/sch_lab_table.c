/************************************************************************
 * NASA Docket No. GSC-18,719-1, and identified as “core Flight System: Bootes”
 *
 * Copyright (c) 2020 United States Government as represented by the
 * Administrator of the National Aeronautics and Space Administration.
 * All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License. You may obtain
 * a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 ************************************************************************/

#include "cfe_tbl_filedef.h" /* Required to obtain the CFE_TBL_FILEDEF macro definition */
#include "sch_lab_tbl.h"
#include "cfe_sb.h" /* Required to use the CFE_SB_MSGID_WRAP_VALUE macro */

/*
** Include headers for message IDs here
*/
#include "ci_lab_msgids.h"
#include "to_lab_msgids.h"
#include "cf_msgids.h"
#include "hs_msgids.h"
#include "md_msgids.h"
#include "fm_msgids.h"
#include "lc_msgids.h"
#include "cs_msgids.h"
#include "mm_msgids.h"
#include "sc_msgids.h"
#include "ds_msgids.h"
#include "hk_msgids.h"
#include "gnc_app_msgids.h"
#include "sim_io_msgids.h"
#include "rcs_msgids.h"
#include "nav_msgids.h"


/*
** SCH Lab schedule table
** When populating this table:
**  1. The entire table is processed (SCH_LAB_MAX_SCHEDULE_ENTRIES) but entries with a
**     packet rate of 0 are skipped
**  2. You can have commented out entries or entries with a packet rate of 0
**  3. If the table grows too big, increase SCH_LAB_MAX_SCHEDULE_ENTRIES
*/

/* clang-format: off */
SCH_LAB_ScheduleTable_t SCH_TBL_Structure =
{
    .TickRate = 10,
    .Config   = {
        {CFE_SB_MSGID_WRAP_VALUE(CFE_ES_SEND_HK_MID),     40, 0}, /* every 4.0 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CFE_EVS_SEND_HK_MID),    42, 0}, /* every 4.2 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CFE_TIME_SEND_HK_MID),   44, 0}, /* every 4.4 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CFE_SB_SEND_HK_MID),     46, 0}, /* every 4.6 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CFE_TBL_SEND_HK_MID),    48, 0}, /* every 4.8 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CI_LAB_SEND_HK_MID),     50, 0}, /* every 5.0 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(TO_LAB_SEND_HK_MID),     52, 0}, /* every 5.2 seconds */
        /* Docking mission apps. Their control cycle runs lock-step on SIM_IO's
        ** SIM_STATE, not on this table; these are the 1 Hz housekeeping
        ** requests (GNC's carries TlmStaleSec for the LC link-loss watchpoint;
        ** NAV and RCS also manage their tables on it). */
        {CFE_SB_MSGID_WRAP_VALUE(GNC_APP_SEND_HK_MID),    10, 0},
        {CFE_SB_MSGID_WRAP_VALUE(SIM_IO_SEND_HK_MID),     10, 0},
        {CFE_SB_MSGID_WRAP_VALUE(RCS_SEND_HK_MID),        10, 0},
        {CFE_SB_MSGID_WRAP_VALUE(NAV_SEND_HK_MID),        10, 0},
        /* LC wall-clock actionpoint group: AP 0 (sim link loss) must evaluate
        ** while no SIM_STATE arrives, so it is sampled here at 1 Hz rather than
        ** by gnc_app's per-cycle request (which samples APs 1..5 and 7). Payload =
        ** LC_SampleAP_Payload_t {StartIndex, EndIndex, UpdateAge, Padding}. */
        {CFE_SB_MSGID_WRAP_VALUE(LC_SAMPLE_AP_MID),       10, 0, 8, {0, 0, 0, 0}},
        /* AP 6 (CS table miscompare, monitor only) watches CS housekeeping:
        ** wall-clock paced like the packet it reads. */
        {CFE_SB_MSGID_WRAP_VALUE(LC_SAMPLE_AP_MID),       10, 0, 8, {6, 6, 0, 0}},
        {CFE_SB_MSGID_WRAP_VALUE(HS_WAKEUP_MID),          10, 0}, /* 1 Hz health & safety monitor cycle */
        {CFE_SB_MSGID_WRAP_VALUE(CF_SEND_HK_MID),         56, 0}, /* every 5.6 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CF_WAKE_UP_MID),         1,  0}, /* 10 Hz: CFDP engine tick */
        {CFE_SB_MSGID_WRAP_VALUE(MD_WAKEUP_MID),          10, 0}, /* 1 Hz: memory dwell sampling (md_dw01.c) */
        {CFE_SB_MSGID_WRAP_VALUE(MD_SEND_HK_MID),         58, 0}, /* every 5.8 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(HS_SEND_HK_MID),         60, 0}, /* every 6.0 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(SC_SEND_HK_MID),          62, 0}, /* every 6.2 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(SC_WAKEUP_MID),           10, 0}, /* 1 Hz: RTS/ATS command processing */
        {CFE_SB_MSGID_WRAP_VALUE(FM_SEND_HK_MID),          66, 0}, /* every 6.6 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(DS_SEND_HK_MID),          68, 0}, /* every 6.8 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(LC_SEND_HK_MID),          10, 0}, /* 1 Hz: actionpoint states for the ground console */
        {CFE_SB_MSGID_WRAP_VALUE(CS_SEND_HK_MID),          72, 0}, /* every 7.2 seconds */
        {CFE_SB_MSGID_WRAP_VALUE(CS_BACKGROUND_CYCLE_MID), 5,  0}, /* 2 Hz: background checksum pass */
        {CFE_SB_MSGID_WRAP_VALUE(MM_SEND_HK_MID),          74, 0}, /* every 7.4 seconds */
        /* 1 Hz RPOD vehicle summary (hk_cpy_tbl.c). Sent on the same tick as
        ** the 1 Hz HK requests above, so it carries the previous second's
        ** values. Payload = HK_SendCombinedPkt_Payload_t {OutMsgToSend}. */
        {CFE_SB_MSGID_WRAP_VALUE(HK_SEND_COMBINED_PKT_MID), 10, 0, 4, {HK_COMBINED_PKT1_MID, 0}},
        {CFE_SB_MSGID_WRAP_VALUE(HK_SEND_HK_MID),          76, 0}, /* every 7.6 seconds */
    }
};

/*
** The macro below identifies:
**    1) the data structure type to use as the table image format
**    2) the name of the table to be placed into the cFE Table File Header
**    3) a brief description of the contents of the file image
**    4) the desired name of the table image binary file that is cFE compatible
*/
CFE_TBL_FILEDEF(SCH_TBL_Structure, SCH_LAB.Schedule, Schedule Lab MsgID Table, sch_lab_table.tbl)
