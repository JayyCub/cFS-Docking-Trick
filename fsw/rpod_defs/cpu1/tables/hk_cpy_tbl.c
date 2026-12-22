/* SPDX-License-Identifier: Apache-2.0 */
/*
** HK copy table — RPOD vehicle summary
**
** Overrides apps/hk/fsw/tables/hk_cpy_tbl.c. HK subscribes to each entry's
** input packet and copies NumBytes from InputOffset into the combined output
** packet at OutputOffset. The output is RPOD_SummaryTlm_t
** (fsw/rpod_defs/inc/rpod_summary_tlm.h) on HK_COMBINED_PKT1_MID. SCH_LAB
** asks HK to send it at 1 Hz, and TO_LAB downlinks it.
**
** Every offset comes from offsetof() on the real packet structs, so a layout
** change in a source packet moves the copy with it. A copy that would run off
** the end of a field fails to compile (RPOD_HK_COPY below).
*/

#include <stddef.h>
#include "cfe.h"
#include "cfe_tbl_filedef.h"
#include "hk_tbl.h"
#include "hk_msgids.h"

#include "rpod_summary_tlm.h"
#include "gnc_app_msgids.h"
#include "gnc_app_msg.h"
#include "nav_msgids.h"
#include "nav_msg.h"
#include "sim_io_msgids.h"
#include "sim_io_msg.h"
#include "rcs_msgids.h"
#include "rcs_msg.h"
#include "lc_msgids.h"
#include "lc_msg.h"
#include "hs_msgids.h"
#include "hs_msg.h"
#include "cs_msgids.h"
#include "cs_msg.h"
#include "ds_msgids.h"
#include "ds_msg.h"

#define SUMMARY_MID HK_COMBINED_PKT1_MID

/* Copy src_first..src_last of the input struct to dst_first..dst_last of the summary */
#define RPOD_HK_COPY(in_mid, in_type, src_first, dst_first, dst_last)                                       \
    {                                                                                                       \
        .InputMid = CFE_SB_MSGID_WRAP_VALUE(in_mid), .InputOffset = offsetof(in_type, src_first),         \
        .OutputMid = CFE_SB_MSGID_WRAP_VALUE(SUMMARY_MID), .OutputOffset = offsetof(RPOD_SummaryTlm_t, dst_first), \
        .NumBytes = offsetof(RPOD_SummaryTlm_t, dst_last) + sizeof(((RPOD_SummaryTlm_t *)0)->dst_last) -    \
                    offsetof(RPOD_SummaryTlm_t, dst_first)                                                  \
    }

/* The source fields copied as one block must sit in the same order and spacing */
#define RPOD_SAME_SPAN(in_type, src_first, src_last, dst_first, dst_last)                                   \
    (offsetof(in_type, src_last) - offsetof(in_type, src_first) ==                                         \
     offsetof(RPOD_SummaryTlm_t, dst_last) - offsetof(RPOD_SummaryTlm_t, dst_first))

CompileTimeAssert(RPOD_SAME_SPAN(GNC_APP_StateTlm_t, Phase, Flags, GncPhase, GncFlags), RPOD_HkGncPhaseSpan);
CompileTimeAssert(RPOD_SAME_SPAN(GNC_APP_StateTlm_t, Range_m, LateralOffset_m, Range_m, LateralOffset_m),
                  RPOD_HkGncGeometrySpan);
CompileTimeAssert(RPOD_SAME_SPAN(NAV_HkTlm_t, PosSigma_m, AttSigma_rad, NavPosSigma_m, NavAttSigma_rad),
                  RPOD_HkNavSigmaSpan);
CompileTimeAssert(RPOD_SAME_SPAN(SIM_IO_HkTlm_t, RxGood, RxBadCrc, SimRxGood, SimRxBadCrc), RPOD_HkSimIoSpan);
CompileTimeAssert(RPOD_SAME_SPAN(RCS_HkTlm_t, RequestCount, SaturatedCount, RcsRequestCount, RcsSaturatedCount),
                  RPOD_HkRcsSpan);
CompileTimeAssert(RPOD_SAME_SPAN(DS_HkPacket_t, Payload.FilteredPktCounter, Payload.PassedPktCounter,
                                 DsFilteredPktCounter, DsPassedPktCounter),
                  RPOD_HkDsSpan);

HK_CopyTable_Array_t HK_CopyTable = {
    /* GNC STATE: sim time; phase and flags; range, closing speed, lateral offset; drift-safe range */
    RPOD_HK_COPY(GNC_APP_STATE_TLM_MID, GNC_APP_StateTlm_t, SimTime_s, SimTime_s, SimTime_s),
    RPOD_HK_COPY(GNC_APP_STATE_TLM_MID, GNC_APP_StateTlm_t, Phase, GncPhase, GncFlags),
    RPOD_HK_COPY(GNC_APP_STATE_TLM_MID, GNC_APP_StateTlm_t, Range_m, Range_m, LateralOffset_m),
    RPOD_HK_COPY(GNC_APP_STATE_TLM_MID, GNC_APP_StateTlm_t, DriftSafeRange_m, DriftSafeRange_m, DriftSafeRange_m),

    /* GNC HK: sim link staleness */
    RPOD_HK_COPY(GNC_APP_HK_TLM_MID, GNC_APP_HkTlm_t, TlmStaleSec, TlmStaleSec, TlmStaleSec),

    /* NAV HK: filter status and 1-sigma position / velocity / attitude */
    RPOD_HK_COPY(NAV_HK_TLM_MID, NAV_HkTlm_t, Status, NavStatus, NavStatus),
    RPOD_HK_COPY(NAV_HK_TLM_MID, NAV_HkTlm_t, PosSigma_m, NavPosSigma_m, NavAttSigma_rad),

    /* SIM_IO HK: frames received good / malformed / bad CRC */
    RPOD_HK_COPY(SIM_IO_HK_TLM_MID, SIM_IO_HkTlm_t, RxGood, SimRxGood, SimRxBadCrc),

    /* RCS HK: allocation requests and how many had to be scaled down */
    RPOD_HK_COPY(RCS_HK_TLM_MID, RCS_HkTlm_t, RequestCount, RcsRequestCount, RcsSaturatedCount),

    /* LC HK: LC state and the packed results of AP 0-7 */
    RPOD_HK_COPY(LC_HK_TLM_MID, LC_HkPacket_t, Payload.CurrentLCState, LcState, LcState),
    RPOD_HK_COPY(LC_HK_TLM_MID, LC_HkPacket_t, Payload.APResults, LcApResults, LcApResults),

    /* HS HK: first app monitor enables word */
    RPOD_HK_COPY(HS_HK_TLM_MID, HS_HkPacket_t, Payload.AppMonEnables, HsAppMonEnables, HsAppMonEnables),

    /* CS HK: table miscompares */
    RPOD_HK_COPY(CS_HK_TLM_MID, CS_HkPacket_t, Payload.TablesCSErrCounter, CsTablesErrCounter, CsTablesErrCounter),

    /* DS HK: recorder write errors; packets filtered out / recorded */
    RPOD_HK_COPY(DS_HK_TLM_MID, DS_HkPacket_t, Payload.FileWriteErrCounter, DsFileWriteErrCounter,
                 DsFileWriteErrCounter),
    RPOD_HK_COPY(DS_HK_TLM_MID, DS_HkPacket_t, Payload.FilteredPktCounter, DsFilteredPktCounter, DsPassedPktCounter),

    /* the remaining entries are zero: CFE_SB_MSGID_RESERVED, unused */
};

CFE_TBL_FILEDEF(HK_CopyTable, HK.CopyTable, RPOD vehicle summary copy table, hk_cpy_tbl.tbl)
