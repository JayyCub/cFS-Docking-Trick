/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RPOD_SUMMARY_TLM_H
#define RPOD_SUMMARY_TLM_H

/*
** RPOD vehicle summary (HK_COMBINED_PKT1_MID), 1 Hz.
**
** One packet with the state a ground operator, or a low-rate link, needs to
** follow a docking: guidance phase and geometry, navigation health, the sim
** link, thruster allocation, fault protection, the app monitor, table
** integrity and the recorder. No flight app builds it. HK assembles it from
** the packets that own each field, as hk_cpy_tbl.c describes, and sends it
** when SCH_LAB asks (sch_lab_table.c). A field keeps its last value until its
** source packet arrives again, so slow sources (CS, DS: every ~7 s) lag.
**
** HK sends the bytes up to the last copied field. The layout has no tail
** padding, so that is sizeof(RPOD_SummaryTlm_t).
*/

#include <stddef.h>
#include "cfe.h"

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;

    /* GNC STATE: latest lock-step cycle */
    double SimTime_s;
    uint8  GncPhase;          /* GNC_APP_PHASE_*                                  */
    uint8  GncFlags;          /* GNC_APP_FLAG_*                                   */
    uint8  LcState;           /* LC HK: LC_STATE_*                                */
    uint8  Spare;
    float  Range_m;           /* port to port                                     */
    float  ClosingSpeed_ms;   /* + = closing                                      */
    float  LateralOffset_m;
    float  DriftSafeRange_m;  /* passive-safety free-drift closest approach       */

    /* GNC HK */
    uint32 TlmStaleSec;       /* seconds with no SIM_STATE                        */

    /* NAV HK */
    uint32 NavStatus;         /* NAV_STATUS_*                                     */
    float  NavPosSigma_m;
    float  NavVelSigma_ms;
    float  NavAttSigma_rad;

    /* SIM_IO HK: the simulation link */
    uint32 SimRxGood;
    uint32 SimRxBadFrame;
    uint32 SimRxBadCrc;

    /* RCS HK */
    uint32 RcsRequestCount;
    uint32 RcsSaturatedCount;

    /* LC HK: actionpoint results for AP 0-7, 4 bits each (as in LC HK) */
    uint8 LcApResults[4];

    /* HS HK: app monitor enables, bit n = hs_amt.c entry n still monitored */
    uint32 HsAppMonEnables;

    /* CS HK / DS HK */
    uint16 CsTablesErrCounter; /* table checksum miscompares (LC AP 6)            */
    uint16 DsFileWriteErrCounter;
    uint32 DsFilteredPktCounter;
    uint32 DsPassedPktCounter;
} RPOD_SummaryTlm_t;

/* A failure here means the layout changed: update hk_cpy_tbl.c and mission_db.py */
CompileTimeAssert(sizeof(RPOD_SummaryTlm_t) == 104, RPOD_SummaryLayoutChanged);
CompileTimeAssert(offsetof(RPOD_SummaryTlm_t, DsPassedPktCounter) + 4 == sizeof(RPOD_SummaryTlm_t),
                  RPOD_SummaryHasTailPadding);

#endif /* RPOD_SUMMARY_TLM_H */
