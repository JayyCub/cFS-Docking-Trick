/* SPDX-License-Identifier: Apache-2.0 */
#ifndef GNC_APP_H
#define GNC_APP_H

#include <float.h>
#include <math.h>
#include "cfe.h"
#include "cfe_perfids.h"
#include "rpod_math.h"
#include "gnc_app_msgids.h"
#include "gnc_app_msg.h"
#include "gnc_app_tbl.h"
#include "gnc_app_eventids.h"
#include "gnc_app_version.h"
#include "sim_io_msgids.h"
#include "sim_io_msg.h"
#include "nav_msgids.h"
#include "nav_msg.h"
#include "rcs_msgids.h"
#include "rcs_msg.h"
#include "lc_msgids.h"
#include "lc_msg.h"

/*
** Pipe configuration
**
** GNC owns no sockets, no sensors and knows nothing about individual
** thrusters: the vehicle state is the NAV app's solution (NAV_SOLUTION_MID),
** and each cycle GNC publishes the impulse it wants (RCS_ACT_REQ_MID) for the
** RCS app to allocate to thrusters. NAV_SOLUTION arrival IS the control-cycle
** trigger (lock-step: SIM_IO -> NAV -> GNC). From SIM_IO's SIM_STATE GNC reads
** only the crew hand controllers and the docking-mechanism switches, plus its
** arrival for the sim-link watchdog.
*/
#define GNC_APP_PIPE_NAME  "GNC_CMD_PIPE"
#define GNC_APP_PIPE_DEPTH 32

/*
** Frames GNC works in (defined by NAV, nav_msg.h):
**   D  docking frame — +Z along the docking axis toward the target port, X/Y
**      lateral. The axial channel steers D Z and the lateral channel D X/Y.
**   B  chaser body — +Z out the docking port, +Y up, right-handed. Every
**      request is rotated from D into B with NAV's attitude before it is sent.
**   L  LVLH — used only by the CW feed-forward and the passive-safety drift
**      prediction.
**
** Actuator interface: GNC outputs the impulse to impart this cycle — P = m·Δv
** (N·s) and L = I·Δω (N·m·s), body frame. The RCS app turns that into
** per-thruster valve on-times from its own thruster table (allocation + PWM +
** minimum impulse bit). GNC needs only mass properties; thruster force,
** geometry and burn timing are RCS table data.
**
** The control-law gains and limits live in the parameter table
** (GNC_ParamTbl_t, gnc_app_tbl.h).
*/

/*
** Target orbit mean motion for the CW feed-forward and the passive-safety
** drift prediction. NAV measures it from the ISS state broadcast (|ω_LI|,
** reported while NAV_STATUS_LVLH_VALID); GNC uses that value when it lies in
** the LEO band below and falls back to the nominal ISS value otherwise
** (no broadcast yet, or a corrupt one). n = sqrt(mu / a³): a ≈ 6778 km
** (400 km) gives 0.00113; the band spans roughly 150 km to 2000 km altitude.
** Not a control gain — it affects fidelity, not aggressiveness.
*/
#define GNC_CW_MEAN_MOTION      0.00113f  /* rad/s, nominal (fallback)           */
#define GNC_CW_MEAN_MOTION_MIN  0.00080f  /* rad/s, accepted from NAV (≈2000 km) */
#define GNC_CW_MEAN_MOTION_MAX  0.00120f  /* rad/s, accepted from NAV (≈150 km)  */

#define GNC_DEG2RAD  0.01745329f  /* π / 180 — shared by attitude and corridor-angle math */

/*
** GNC cycle period — not a compile-time constant. Each SIM_STATE carries
** CycleDt_s (the sim time one lock-step cycle covers, nominally 0.2 s / 5 Hz,
** set by the simulation). Samples outside this range are rejected rather than
** fed to the CW feed-forward.
*/
#define GNC_MIN_CYCLE_DT_S 0.01f
#define GNC_MAX_CYCLE_DT_S 1.0f

/*
** LC actionpoint rate group sampled by GNC at the end of every control cycle.
**
** LC evaluates watchpoints as packets arrive but actionpoints only when asked
** (LC_SAMPLE_AP_MID). On a flight vehicle the scheduler sends that request in
** the minor-frame slot right after GNC; here the lock-step SIM_STATE *is* the
** minor frame, so GNC closes its own cycle with the request. That keeps the
** per-cycle monitors in sim time — LC's persistence counts cycles, not wall
** seconds, even when the sim runs faster than real time. The wall-clock group
** (link loss, which must evaluate when no SIM_STATE arrives) is sampled by
** SCH_LAB instead. Indices must match fsw/rpod_defs/cpu1/tables/lc_def_adt.c.
*/
#define GNC_APP_LC_CYCLE_AP_FIRST 1
#define GNC_APP_LC_CYCLE_AP_LAST  5
/* Loss of attitude control, in a request of its own: AP 6 between them is
** SCH_LAB's, and must not be sampled at cycle rate (RTS 4 makes it ACTIVE for a
** moment, and then a latched table miscompare would start its RTS). */
#define GNC_APP_LC_ATT_LOSS_AP    7

/* Upper bound GNC_CheckParams puts on (PassiveSafeHorizon_s -
** PassiveSafeStart_s) / DriftStep_s, the number of free-drift prediction
** steps per cycle, so a table typo cannot stretch the control cycle. The
** default table gives (5600 - 120) / 20 = 274. */
#define GNC_DRIFT_MAX_SAMPLES 1000.0f

/* Seconds of silence after which a returning SIM_STATE is worth an event */
#define GNC_LINK_RESTORED_EVT_SEC 2

/* Ground command function codes: gnc_app_msg.h (shared with the SC RTS tables) */

/*
** CFE_TBL validator return code — GNC_APP_ValidateParamTbl returns this (rather
** than CFE_SUCCESS) when a loaded table image fails a sanity check, so
** CFE_TBL_Load/Manage rejects it and keeps running on the last-known-good table.
*/
#define GNC_APP_TBL_VALIDATE_ERR (0xc0000010)

/*
** Ground command message structures.
** Each command carries only a CCSDS primary + secondary header (no payload).
** Individual typedefs are kept separate so sizeof() checks remain unambiguous
** and payloads can be added per-command in a future update without refactoring.
*/
typedef GNC_APP_NoArgsCmd_t GNC_APP_NoopCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_ResetCountersCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_HoldCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_GoCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_AbortCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_UndockArmCmd_t;
typedef GNC_APP_NoArgsCmd_t GNC_APP_UndockCmd_t;

/*
** GNC operational phase — drives which control law is active each cycle.
**
** Modelled after real proximity-ops guidance state machines (e.g. Dragon RPOD):
**   IDLE    — no valid telemetry, or ABORT latched. All thrust inhibited.
**             Auto-promotes to CORRECT on first telemetry (unless AbortLatch set).
**   CORRECT — lateral offset exceeds gate; station-keep axially while
**             driving Pos_X/Y to zero before committing to an approach.
**   APPROACH— on-axis; proportional axial guidance + lateral position hold.
**   DOCKED  — contact confirmed; all thrust inhibited.
**   HOLD    — ground-commanded hold; station-keep (no axial closure).
**             Entered only by GNC_APP_HOLD_CC. Released only by GNC_APP_GO_CC.
**
**   MANUAL  — crew flying on the hand controllers (THC accel command, RHC rate
**             command with rate hold). Entered on any stick deflection from any
**             undocked phase; released only by GO (-> CORRECT) or ABORT.
**   DEPART  — abort: collision-avoidance manoeuvre. Retreat
**             along the docking axis until the free drift is passively safe,
**             then IDLE. GO is refused until it completes; the crew can still
**             take over on the sticks.
**   UNDOCK  — undocking and departure, in steps (GNC_APP_UNDOCK_*). Entered
**             from DOCKED by UNDOCK_ARM then UNDOCK. No thrust until the
**             springs have carried the vehicle clear; ends in IDLE.
**
** ABORT command sets AbortLatch and starts DEPART (IDLE if already stopped);
** after the manoeuvre all thrust is inhibited until GO.
**
** Autonomous transitions (CORRECT ↔ APPROACH) are managed by GNC_APP_SelectPhase()
** with hysteresis: entry needs LatEntryThreshold_m plus the settle gate, revert
** needs CorridorMarginOut of the corridor radius (or AttRevertThreshold_deg).
** Every transition generates a GNC_APP_PHASE_INF_EID EVS event for ground visibility.
*/
typedef enum
{
    GNC_PHASE_IDLE     = GNC_APP_PHASE_IDLE,     /* awaiting telemetry / abort latched      */
    GNC_PHASE_CORRECT  = GNC_APP_PHASE_CORRECT,  /* lateral correction + axial station-keep */
    GNC_PHASE_APPROACH = GNC_APP_PHASE_APPROACH, /* final approach — axial + lateral hold   */
    GNC_PHASE_DOCKED   = GNC_APP_PHASE_DOCKED,   /* docked — all thrust inhibited           */
    GNC_PHASE_HOLD     = GNC_APP_PHASE_HOLD,     /* ground-commanded hold — await GO        */
    GNC_PHASE_MANUAL   = GNC_APP_PHASE_MANUAL,   /* crew hand-controller flight — await GO  */
    GNC_PHASE_DEPART   = GNC_APP_PHASE_DEPART,   /* abort retreat (CAM) in progress         */
    GNC_PHASE_UNDOCK   = GNC_APP_PHASE_UNDOCK    /* undocking and departure in progress     */
} GNC_Phase_t;

/* Hold point 0 is for approaches that start outside it */
typedef enum
{
    GNC_HOLDPT0_UNDECIDED = 0, /* no valid relative navigation since the approach started */
    GNC_HOLDPT0_ARMED     = 1, /* started outside: will stop there, once                   */
    GNC_HOLDPT0_SKIPPED   = 2  /* started inside, disabled, or already used                */
} GNC_HoldPt0_t;

/*
** Per-cycle GNC input, assembled in GNC_APP_ProcessNavSolution from the NAV
** solution (vehicle state) and the latest SIM_STATE (crew and mechanism
** hardware). Frames (nav_msg.h):
**
**   docking frame D: X/Y lateral, +Z along the docking axis toward the target
**                    port, origin at the target port face; NAV derives it from
**                    the ISS attitude broadcast and the table geometry
**   LVLH L:          NASA convention, +X V-bar, +Y negative orbit normal,
**                    +Z nadir; origin at the ISS centre of mass
**   body B:          +Z out the docking port, +Y up, right-handed
*/
typedef struct
{
    /* NAV solution */
    float Range_m;                   /* port to port (m)                                         */
    float ClosingSpeed_ms;           /* port closing rate along D +Z, + = closing (m/s)          */
    float LateralOffset_m;           /* port distance from the docking axis (m)                  */
    float LatOffset_X, LatOffset_Y;  /* signed port lateral offset, D X/Y (m)                    */
    float PortPos_D[3];              /* chaser port - target port, docking frame (m)             */
    float LatVel_X, LatVel_Y;        /* lateral velocity the lateral channel steers on (m/s):
                                     ** port point (D) or CoM (LVLH), per LatVelAtPort          */
    float RelPos_X, RelPos_Y, RelPos_Z; /* chaser CoM - ISS CoM, LVLH (m) — CW feed-forward     */
    float RelVel_X, RelVel_Y, RelVel_Z; /* (m/s)                                                */
    float AngVel_X, AngVel_Y, AngVel_Z; /* body rate relative to LVLH, bias-corrected (rad/s)   */
    float PitchError_deg;            /* attitude error, body X/Y/Z rotation to the docking       */
    float YawError_deg;              /* attitude (quaternion based, NAV)                         */
    float RollError_deg;
    float DeltaV_B[3];               /* IMU-measured Δv over the cycle that just ended (m/s)     */
    float AttQuat_L[4];              /* q_L_B, NAV attitude estimate                             */
    float DockQuat_L[4];             /* q_L_D, docking frame axes in LVLH                        */
    float MeanMotion_rads;           /* target orbit mean motion for CW (NAV, or the nominal)    */
    bool  RelNavValid;               /* relative position/velocity usable                        */
    bool  AttValid;                  /* attitude error usable                                    */
    bool  RateValid;                 /* AngVel usable                                            */
    bool  DvValid;                   /* DeltaV_B usable                                          */

    /* SIM_STATE hardware */
    float Thc[3];   /* crew translation hand controller, body X/Y/Z, -1..+1 */
    float Rhc[3];   /* crew rotation hand controller, pitch/yaw/roll, -1..+1 */
    bool  Captured; /* soft-capture latches engaged                          */
    bool  Attached; /* Captured, or the hooks still sense hard mate          */
} GNC_APP_Input_t;

/* HK and per-cycle STATE telemetry packets: gnc_app_msg.h */

/*
** Application global data
*/
typedef struct
{
    uint32            RunStatus;
    CFE_SB_PipeId_t   CmdPipe;
    GNC_APP_HkTlm_t   HkTlm;

    /* GNC phase state — persists across wakeup cycles to support hysteresis */
    GNC_Phase_t        Phase;
    bool               AbortLatch;   /* set by ABORT cmd; inhibits IDLE→CORRECT until GO */
    GNC_HoldPt0_t      HoldPt0;      /* undecided until guidance first runs after boot or ABORT+GO */
    bool               HoldPt1Armed; /* true until hold point 1 fires; re-armed by ABORT+GO */
    bool               HoldPt2Armed; /* true until hold point 2 fires; re-armed by ABORT+GO */
    float              HoldRange_m;  /* Range_m captured at HOLD entry; axial position target */
    bool               HoldRangePending; /* HOLD commanded without a usable relative solution:
                                         ** HoldRange_m is captured on the first valid cycle */
    uint32             SettleCounter; /* consecutive cycles the CORRECT->APPROACH settle gate
                                       ** (position + velocity + attitude rate) has held; reset
                                       ** to 0 on any cycle where a condition fails */
    bool               BadCtrlLatched; /* true while the last ComputeControl output was non-finite;
                                        ** suppresses repeat GNC_APP_BAD_CTRL_EID events for the same episode */

    /* Axial actuator-health monitor — compares the previous cycle's commanded
    ** axial burn against the body-axis Δv the IMU measured this cycle. GNC
    ** only measures (UnderDeliveryStreak, published in STATE); LC decides when
    ** that is an anomaly and SC responds — see GNC_APP_CheckActuatorHealth. */
    float              PrevAchievedPz_Ns;   /* axial impulse RCS actually commanded last cycle (N·s) */
    float              PrevAchievedP_Ns[3]; /* full linear impulse RCS commanded last cycle, body (N·s):
                                             ** the open-loop CAM Δv count when the IMU is out */
    bool               PrevBurnValid;       /* PrevAchievedPz_Ns is valid for the previous Seq       */
    uint32             UnderDeliveryStreak; /* consecutive cycles where the measured axial Δv came in
                                             ** well under what PrevAchievedPz_Ns predicted */

    /* Latest inputs (single-task ownership — no mutex needed) */
    GNC_APP_Input_t    LatestIn;           /* input of the most recent control cycle         */
    bool               HaveTlm;            /* at least one SIM_STATE received                */
    bool               TlmSinceLastHk;     /* SIM_STATE seen since the previous 1 Hz HK tick */
    bool               InCorridor;         /* port offset inside the approach cone (NAV)      */
    bool               NavInvalidLatched;  /* NAV relative solution unusable — reported once  */

    /* Guidance monitors and abort manoeuvre */
    float              FfAccum_D[3];       /* CW feed-forward Δv accumulated, docking frame    */
    uint32             OverspeedStreak;    /* cycles above the approach envelope               */
    uint32             CorridorStreak;     /* cycles outside the cone inside CorridorCheckRange */
    bool               NavAcquired;        /* relative nav usable since guidance (re)started    */
    uint32             NavLostStreak;      /* cycles without it since then                      */
    bool               AttAcquired;        /* attitude has settled since guidance (re)started  */
    uint32             AttLossStreak;      /* cycles above AttLossThreshold_deg since then     */
    float              DriftSafeRange_m;   /* predicted closest free-drift approach (STATE)    */
    bool               DriftSafe;          /* DriftSafeRange_m >= PassiveSafeRange_m           */
    float              CamDv_ms;           /* DEPART, UNDOCK burn: retreat Δv delivered        */
    uint32             CamCycles;          /* DEPART, UNDOCK burn: cycles so far               */
    float              CamLastCmd_ms;      /* DEPART: retreat Δv requested last cycle — counted
                                           ** as delivered when the IMU can't measure it      */

    /* Undocking */
    uint16             UndockStep;         /* GNC_APP_UNDOCK_*                                 */
    float              UndockTime_s;       /* simulated time in this step                      */
    float              UndockNavLost_s;    /* time without relative nav since release          */
    bool               ReleaseCommanded;   /* the hooks have been told to open: DOCKED with the
                                           ** switches clear now means free, and GO is refused */

    /* Hardware readings from the latest SIM_STATE, matched to the NAV solution by Seq */
    uint32             HwSeq;
    float              HwThc[3];
    float              HwRhc[3];
    uint32             HwMechFlags;
    uint32             HwSeqMismatches;    /* NAV solutions with no SIM_STATE of the same Seq */

    uint32             PrevSeq;            /* Seq of the previous cycle (continuity check)   */
    bool               HavePrevSeq;

    /* Actuator command output (SB) */
    RCS_ActReqMsg_t    ActReqMsg;

    /* Per-cycle state telemetry and the LC sample request that closes each cycle */
    GNC_APP_StateTlm_t StateTlm;
    LC_SampleAPCmd_t   LcSampleCmd;

    /* CFE_TBL parameter table */
    CFE_TBL_Handle_t        ParamTblHandle;
    const GNC_ParamTbl_t   *ParamTblPtr;    /* held only during a control cycle, else NULL */
} GNC_APP_Data_t;

extern GNC_APP_Data_t GNC_APP_Data;

/*
** Control output — impulse to impart this cycle, body frame.
** Computed by GNC_APP_ComputeControl, published by GNC_APP_PublishCommand.
*/
typedef struct
{
    float Px, Py, Pz;   /* linear impulse  (N·s)   = VehicleMass × Δv          */
    float Lx, Ly, Lz;   /* angular impulse (N·m·s) = Inertia × Δω per axis     */
} GNC_Control_t;

/*
** Function prototypes
*/
void         GNC_APP_Main(void);
CFE_Status_t GNC_APP_Init(void);
void         GNC_APP_ProcessSimState(const SIM_IO_SimStateMsg_t *Msg);
void         GNC_APP_ProcessNavSolution(const NAV_SolutionMsg_t *Msg);
void         GNC_APP_ProcessThrusterCmd(const SIM_IO_ThrusterCmdMsg_t *Msg);
void         GNC_APP_SendHk(void);
void         GNC_APP_ProcessCmd(CFE_SB_Buffer_t *MsgBuf);
/* Table consistency check used by the CFE_TBL validator: NULL if the image is
** usable, else the reason it is not. No cFE calls (unit-testable). */
const char  *GNC_CheckParams(const GNC_ParamTbl_t *p);
/* Publishes the impulse request as RCS_ACT_REQ_MID, tagged with the Seq of
** the SIM_STATE it answers so the simulation can release that lock-step cycle. */
void         GNC_APP_PublishCommand(const GNC_Control_t *ctrl, uint32 Seq);

#endif /* GNC_APP_H */
