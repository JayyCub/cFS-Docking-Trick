/* SPDX-License-Identifier: Apache-2.0 */
/*
** MD dwell table 1 — GNC internals
**
** Overrides apps/md/fsw/tables/md_dw01.c. Memory Dwell reads these
** GNC_APP_Data fields straight from RAM, by symbol, and downlinks them as dwell
** packet 1 (MD_DWELL_PKT_MID_BASE). None of them is in GNC's own telemetry:
** they are the state behind its decisions (why it will or won't leave HOLD,
** enter APPROACH, end the retreat). The power-on RTS (sc_rts001.c) loads and
** activates this table, and because it is ENABLED the dwell then runs. MD
** stop/start dwell and jam commands change it in flight.
**
** MD wakes at 1 Hz (sch_lab_table.c). An entry's Delay is the number of
** wakeups before the next entry is sampled, so every entry but the last has
** Delay 0. That makes the packet one consistent 1 Hz snapshot.
**
** Offsets and lengths come from the GNC_APP_Data_t definition
** (gnc_app/fsw/src/gnc_app.h), so they follow the struct when it changes.
** The ground decodes the packet with mission_db.MD_GNC_DWELL, which
** tests/ground/test_fsw_parity.py checks against this list.
*/

#include <stddef.h>
#include "cfe.h"
#include "cfe_tbl_filedef.h"
#include "md_extern_typedefs.h"
#include "md_tbldefs.h"
#include "md_tblstruct.h"
#include "md_platform_cfg.h"
#include "md_interface_cfg.h"
#include "gnc_app.h"

#define GNC_FIELD_LEN(f) ((uint16)sizeof(((GNC_APP_Data_t *)0)->f))

/* One dwell entry on a GNC_APP_Data field; delay = wakeups before the next sample */
#define MD_GNC(field, delay)                                                                         \
    {                                                                                                \
        .Length = GNC_FIELD_LEN(field), .Delay = (delay),                                           \
        .DwellAddress = {.Offset = offsetof(GNC_APP_Data_t, field), .SymName = "GNC_APP_Data" }     \
    }

MD_DwellTableLoad_t MD_Default_Dwell1_Tbl = {
    .Enabled = MD_Dwell_States_ENABLED,
#if MD_INTERFACE_SIGNATURE_OPTION == 1
    .Signature = "GNC internals",
#endif
    .Entry = {
        MD_GNC(Phase, 0),               /* GNC_Phase_t, 4 bytes                                  */
        MD_GNC(AbortLatch, 0),          /* only GO clears it; HOLD flies no thrust while set     */
        MD_GNC(HoldPt1Armed, 0),
        MD_GNC(HoldPt2Armed, 0),
        MD_GNC(HoldRangePending, 0),    /* HOLD waiting for a usable relative solution           */
        MD_GNC(BadCtrlLatched, 0),      /* last control output was non-finite                    */
        MD_GNC(DriftSafe, 0),           /* passive-safety verdict behind DEPART -> IDLE          */
        MD_GNC(NavInvalidLatched, 0),
        MD_GNC(HoldRange_m, 0),         /* HOLD axial position target                            */
        MD_GNC(SettleCounter, 0),       /* CORRECT -> APPROACH settle gate progress              */
        MD_GNC(UnderDeliveryStreak, 0), /* the 32-bit counter behind STATE's 16-bit copy         */
        MD_GNC(PrevAchievedPz_Ns, 0),   /* axial impulse RCS delivered last cycle                */
        MD_GNC(CamCycles, 0),           /* DEPART cycles so far                                  */
        MD_GNC(CamLastCmd_ms, 0),
        MD_GNC(HwSeqMismatches, 0),     /* NAV solutions without a same-Seq SIM_STATE            */
        MD_GNC(LatestIn.MeanMotion_rads, 1), /* orbit rate CW is using (NAV, or the nominal)     */
    },
};

CFE_TBL_FILEDEF(MD_Default_Dwell1_Tbl, MD.DWELL_TABLE1, MD Dwell Table 1 GNC internals, md_dw01.tbl)
