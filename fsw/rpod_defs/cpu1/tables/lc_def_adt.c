/* SPDX-License-Identifier: Apache-2.0 */
/*
** LC Actionpoint Definition Table — docking mission
**
** Overrides apps/lc/fsw/tables/lc_def_adt.c. An actionpoint combines
** watchpoints (lc_def_wdt.c) in an RPN equation; when the equation is TRUE on
** MaxFailsBeforeRTS consecutive samples, LC emits EventText and asks SC to
** start RTSId (fsw/rpod_defs/cpu1/tables/sc_rts00N.c). LC then sets the actionpoint
** PASSIVE so a persisting fault doesn't restart the RTS every sample — RTS 4
** (FDIR re-arm) sets them ACTIVE again once the operator has recovered.
**
** Actionpoints are only evaluated when LC is asked to sample them, in two rate
** groups:
**   AP 0, 6   SCH_LAB, 1 Hz wall clock — 0 must evaluate while the sim is silent.
**   AP 1..5, 7  gnc_app, end of every lock-step cycle (GNC_APP_LC_CYCLE_AP_*) —
**             persistence counts sim cycles, not wall seconds.
**
**   AP  Fails when                                          Response
**   0   link silent >= 2 s AND NOT docked AND NOT aborted  RTS 2: GNC ABORT
**   1   axial under-delivery >= 3 cycles AND APPROACH      RTS 3: GNC HOLD
**   2   NAV relative solution unusable after it was good,  RTS 2: GNC ABORT
**       10 cycles in a row in APPROACH, 50 in CORRECT / HOLD
**   3   >= 5 LIDAR fixes rejected in a row AND APPROACH    RTS 3: GNC HOLD
**   4   closing faster than the approach envelope, 5       RTS 3: GNC HOLD
**       cycles in a row (APPROACH / HOLD only)
**   5   outside the approach cone inside 20 m, 5 cycles    RTS 2: GNC ABORT
**       in a row (CORRECT / APPROACH / HOLD only)
**   6   a CS-checksummed table miscompared                 none (monitor only)
**   7   attitude error above 12 deg after settling, 5      RTS 2: GNC ABORT
**       cycles in a row (CORRECT / APPROACH / HOLD only)
**
** AP 6 is PASSIVE by design and RTS 4 puts it back to PASSIVE after
** re-arming the rest. CS's miscompare counter only clears on a CS reset, so
** an ACTIVE AP would fire again on every re-arm. A table miscompare also
** has no single safe response: the ground reads which table it was from
** CS and decides. LC still evaluates it, reports FAIL in its housekeeping
** and sends "AP failed while passive" events. Rate group: SCH_LAB 1 Hz,
** with AP 0.
**
** HOLD, not ABORT, for the actuator anomaly: the monitor can false-alarm
** (contact forces, CW drift on tiny burns), and HOLD stops the closure while
** still flying — the ground decides with GO or ABORT.
**
** ABORT for a lost navigation solution: closing on the port blind is the one
** thing that must not continue, a HOLD without it is a drift beside the
** station, and the abort manoeuvre needs no relative navigation. CORRECT and
** HOLD wait 10 s, not 2: NAV takes about 4 s to converge again when it restarts
** its filter after a LIDAR jump, and that is meant to end in a HOLD. HOLD for
** rejected LIDAR fixes: NAV is still coasting on a good solution, but something
** disagrees — stop closing and look.
**
** Approach envelope (the phase gating is in GNC's streak counters): too fast
** is HOLD — stopping the closure fixes it; outside the corridor close in is
** ABORT — the vehicle is where it must not be. Loss of attitude control is
** ABORT too: a HOLD needs the control that was just lost, and every further
** cycle turns the retreat's thrusters further from the way out.
*/

#include "cfe_tbl_filedef.h"
#include "cfe_evs_extern_typedefs.h"
#include "lc_platform_cfg.h"
#include "lc_msgdefs.h"
#include "lc_tbl.h"
#include "lc_eventids.h"
#include "dock_fdir.h" /* DOCK_RTS_ABORT, DOCK_RTS_HOLD */

CFE_TBL_FileDef_t CFE_TBL_FileDef = { "LC_ADT",
                                      LC_APP_NAME "." LC_ADT_TABLENAME,
                                      "LC actionpoint definition table",
                                      "lc_def_adt.tbl",
                                      (sizeof(LC_ADTEntry_t) * LC_MAX_ACTIONPOINTS) };

#define LC_ADT_UNUSED                                    \
    {                                                    \
        .DefaultState      = LC_APSTATE_NOT_USED,        \
        .MaxPassiveEvents  = 0,                          \
        .MaxPassFailEvents = 0,                          \
        .MaxFailPassEvents = 0,                          \
        .RTSId             = 0,                          \
        .MaxFailsBeforeRTS = 0,                          \
        .EventType         = CFE_EVS_EventType_INFORMATION, \
        .EventID           = 0,                          \
        .EventText         = {" "},                      \
        .RPNEquation       = {0, LC_RPN_EQUAL},          \
    }

LC_ADTEntry_t LC_ADT[LC_MAX_ACTIONPOINTS] = {
    /* #0: Sim link loss -> RTS 2 (GNC ABORT). Rate group: SCH_LAB 1 Hz. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_ABORT,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_CRITICAL,
        .EventID           = LC_BASE_AP_EID + 0,
        .EventText         = {"GNC sim link loss: ABORT"},
        /* silent AND NOT docked AND NOT already aborted */
        .RPNEquation       = {0, 1, LC_RPN_NOT, LC_RPN_AND, 2, LC_RPN_NOT, LC_RPN_AND, LC_RPN_EQUAL},
    },

    /* #1: Axial actuator under-delivery on approach -> RTS 3 (GNC HOLD). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_HOLD,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_ERROR,
        .EventID           = LC_BASE_AP_EID + 1,
        .EventText         = {"Axial under-delivery: HOLD"},
        /* streak AND APPROACH */
        .RPNEquation       = {3, 4, LC_RPN_AND, LC_RPN_EQUAL},
    },

    /* #2: NAV relative solution lost under guidance -> RTS 2 (GNC ABORT). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_ABORT,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_CRITICAL,
        .EventID           = LC_BASE_AP_EID + 2,
        .EventText         = {"Relative navigation lost: ABORT"},
        /* (lost 10 cycles AND APPROACH) OR lost 50 cycles */
        .RPNEquation       = {5, 4, LC_RPN_AND, 11, LC_RPN_OR, LC_RPN_EQUAL},
    },

    /* #3: LIDAR fixes rejected on approach -> RTS 3 (GNC HOLD). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_HOLD,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_ERROR,
        .EventID           = LC_BASE_AP_EID + 3,
        .EventText         = {"LIDAR fixes rejected: HOLD"},
        /* rejects AND APPROACH */
        .RPNEquation       = {6, 4, LC_RPN_AND, LC_RPN_EQUAL},
    },

    /* #4: Approach overspeed -> RTS 3 (GNC HOLD). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_HOLD,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_ERROR,
        .EventID           = LC_BASE_AP_EID + 4,
        .EventText         = {"Approach overspeed: HOLD"},
        .RPNEquation       = {7, LC_RPN_EQUAL},
    },

    /* #5: Out of the approach corridor -> RTS 2 (GNC ABORT). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_ABORT,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_CRITICAL,
        .EventID           = LC_BASE_AP_EID + 5,
        .EventText         = {"Out of corridor: ABORT"},
        .RPNEquation       = {8, LC_RPN_EQUAL},
    },

    /* #6: CS table miscompare — monitor only, no RTS (see header). Rate group: SCH_LAB 1 Hz. */
    {
        .DefaultState      = LC_APSTATE_PASSIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_HOLD, /* never started while PASSIVE; LC requires a valid RTS */
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_ERROR,
        .EventID           = LC_BASE_AP_EID + 6,
        .EventText         = {"Table checksum miscompare"},
        .RPNEquation       = {9, LC_RPN_EQUAL},
    },

    /* #7: Attitude control lost -> RTS 2 (GNC ABORT). Rate group: GNC cycle. */
    {
        .DefaultState      = LC_APSTATE_ACTIVE,
        .MaxPassiveEvents  = 2,
        .MaxPassFailEvents = 2,
        .MaxFailPassEvents = 2,
        .RTSId             = DOCK_RTS_ABORT,
        .MaxFailsBeforeRTS = 1,
        .EventType         = CFE_EVS_EventType_CRITICAL,
        .EventID           = LC_BASE_AP_EID + 7,
        .EventText         = {"Attitude control lost: ABORT"},
        .RPNEquation       = {10, LC_RPN_EQUAL},
    },

    /* #8 .. #175: unused */
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED,
    LC_ADT_UNUSED
};

/* Fails to compile if LC_MAX_ACTIONPOINTS changes and the unused padding above is not regenerated */
typedef char LC_ADT_size_check[(sizeof(LC_ADT) / sizeof(LC_ADT[0]) == 176) ? 1 : -1];
