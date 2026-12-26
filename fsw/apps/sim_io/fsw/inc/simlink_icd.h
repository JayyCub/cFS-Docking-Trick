/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIMLINK_ICD_H
#define SIMLINK_ICD_H

/*
** SimLink ICD — wire format between the simulated world (NASA Trick + JEOD:
** orbital dynamics and the vehicle "hardware") and cFS (SIM_IO app). The Trick
** sim compiles against this same header (sim/models/simlink), so there is a
** single definition; see docs/SIMLINK_ICD.md for the full interface.
**
** Every frame is:
**
**     SIMLINK_Header_t | payload | SIMLINK_Trailer_t
**
** little-endian, no padding (every field is naturally aligned — the static
** asserts below enforce it so the layout can't silently drift).
**
** Lock-step: the sim sends one SIM_STATE frame per GNC cycle with an
** incrementing Seq, then blocks until a THRUSTER_CMD frame echoing that same
** Seq comes back. cFS is therefore scheduled by simulation time, not by a
** wall-clock timer, and every run with the same inputs is repeatable.
**
** v3 (realism phase 2): cFS now does thruster allocation and PWM itself, so
** the command is per-thruster valve on-times, not a wrench; SIM_STATE carries
** the crew hand-controller deflections so manual flight also goes through FSW.
**
** v4 (realism phase 4): SIM_STATE carries raw sensor readings (IMU, star
** tracker, relative-pose LIDAR, docking-mechanism switches) instead of
** truth-derived navigation. The cFS NAV app does the navigation.
**
** v5 (realism phase 4b): the LIDAR also reports its pose solution — the
** target port's orientation relative to the sensor (RpsQuat), inside its
** pose range.
**
** v6 (Trick/JEOD world): the world is a real orbit (JEOD: GGM05C gravity, MET
** atmosphere, Sun/Moon, Earth rotation) instead of a non-rotating LVLH box, so
** the sensors report what real ones do:
**   - the star tracker gives INERTIAL attitude (J2000), not LVLH attitude;
**   - the gyro measures inertial rate (an LVLH-held vehicle reads orbit rate);
**   - a GPS receiver gives the chaser's own J2000 position/velocity;
**   - the ISS broadcasts its navigated state vector and attitude over the
**     proximity link, which is how FSW knows where LVLH is.
** All frames are right-handed (the v5 Unity frames were left-handed).
**
** v7: THRUSTER_CMD carries MechCmd, flight software's command to the docking
** mechanism, so that a docked vehicle can be released.
**
** v8: SIM_STATE carries the docking camera's readings (CamXY, CamMask), at the
** end, so nothing else moved.
**
** v9: THRUSTER_CMD carries IsolMask, the isolation valves flight software wants
** closed, at the end of the payload.
*/

#include <stddef.h> /* offsetof */

#include "common_types.h"

#define SIMLINK_SYNC_WORD 0x324B4C53u /* bytes 'S','L','K','2' on the wire (LE) */
#define SIMLINK_VERSION   9u

#define SIMLINK_TYPE_SIM_STATE    1u /* sim -> cFS, once per GNC cycle              */
#define SIMLINK_TYPE_THRUSTER_CMD 3u /* cFS -> sim, echoes the SIM_STATE Seq        */
                                     /* (type 2 = v2 WRENCH_CMD, retired)            */

#define SIMLINK_NUM_THRUSTERS 16u

#define SIMLINK_MAX_FRAME_BYTES 512u

typedef struct
{
    uint32 Sync;      /* SIMLINK_SYNC_WORD                                         */
    uint16 Version;   /* SIMLINK_VERSION                                           */
    uint16 Type;      /* SIMLINK_TYPE_*                                            */
    uint32 Seq;       /* sim GNC-cycle counter; commands echo the state's Seq       */
    uint32 Length;    /* total frame bytes, header + payload + trailer             */
    double SimTime_s; /* simulation time at the cycle boundary (s)                 */
} SIMLINK_Header_t;

typedef struct
{
    uint16 Crc;   /* CRC-16/CCITT-FALSE over every byte before this field */
    uint16 Spare;
} SIMLINK_Trailer_t;

/* SensorValid bits in SIMLINK_SimState_t: the device produced a reading this cycle */
#define SIMLINK_SENSOR_IMU      0x01u /* GyroRate_B and DeltaV_B                                */
#define SIMLINK_SENSOR_ST       0x02u /* StQuat                                                 */
#define SIMLINK_SENSOR_RPS      0x04u /* RpsRange/Az/El — target in field of view and in range */
#define SIMLINK_SENSOR_RPS_POSE 0x08u /* RpsQuat — close enough for a pose solution             */
#define SIMLINK_SENSOR_GPS      0x10u /* GpsPos_I / GpsVel_I — receiver has a fix (v6)          */
#define SIMLINK_SENSOR_ISS_LINK 0x20u /* IssPos_I / IssVel_I / IssQuat — fresh ISS broadcast (v6) */
#define SIMLINK_SENSOR_CAM      0x40u /* CamXY — the camera sees at least one feature (v8)       */

#define SIMLINK_CAM_FEATURES 8

/* MechFlags bits in SIMLINK_SimState_t: docking-mechanism switches */
#define SIMLINK_MECH_CAPTURE      0x1u /* soft capture: all three capture latches engaged          */
#define SIMLINK_MECH_RING_CONTACT 0x2u /* soft-capture ring deflected off its stowed pose (v6)     */
#define SIMLINK_MECH_HARD_MATE    0x4u /* hard capture: ring retracted and structural hooks closed (v6) */

/* MechCmd bits in SIMLINK_ThrusterCmd_t: commands to the docking mechanism (v7) */
#define SIMLINK_MECH_CMD_RELEASE 0x1u /* open the hooks and push off. The sim acts after
                                      ** SIMLINK_RELEASE_FRAMES answers in a row that ask for it;
                                      ** one that does not, or a lost link, takes it back        */
#define SIMLINK_RELEASE_FRAMES   5u

/*
** SIM_STATE payload — raw sensor readings, sampled at the cycle boundary.
**
** Frames (all right-handed):
**   body (B)   chaser structural axes: +Z out the docking port, +Y "up" (the
**              crew's head-up direction), +X = Y × Z; origin at the centre of
**              mass — the same frame as the RCS thruster table.
**   J2000 (I)  Earth-centred inertial, mean equator and equinox of J2000 (JEOD's
**              Earth.inertial frame).
**   ISS (T)    ISS structural axes (+X forward, +Y starboard, +Z nadir).
**   sensor (S) the relative-pose sensor's own axes, boresight +Z.
**
** Quaternions are (x, y, z, w), Hamilton convention, and rotate vectors from the
** second-named frame into the first: StQuat = q_I_B, so v_I = q ⊗ v_B ⊗ q*.
*/
typedef struct
{
    float  CycleDt_s;   /* sim time covered by one GNC cycle (s)                         */
    uint32 SensorValid; /* SIMLINK_SENSOR_*                                              */

    /* IMU (near the CoM; lever-arm effects included in the reading) */
    float GyroRate_B[3]; /* body angular rate relative to INERTIAL space (rad/s)          */
    float DeltaV_B[3];   /* non-gravitational velocity change over the cycle that just
                         ** ended (m/s) — thrust, contact, drag; free fall reads ~zero   */

    /* Star tracker */
    float StQuat[4]; /* q_I_B, body attitude in J2000 (x, y, z, w)                        */

    /* Relative-pose sensor (LIDAR): line of sight to the target docking port's
    ** reflector, sensor frame. Az = atan2(x, z), El = asin(y / range). */
    float RpsRange_m;
    float RpsAz_rad;
    float RpsEl_rad;
    float RpsQuat[4]; /* q_S_TP: target port axes in the sensor frame (x, y, z, w)           */

    uint32 MechFlags; /* SIMLINK_MECH_*                                                    */

    float Thc[3]; /* crew translation hand controller, body X/Y/Z, -1..+1                */
    float Rhc[3]; /* crew rotation hand controller, body X/Y/Z (pitch/yaw/roll), -1..+1  */

    /* GPS receiver (v6): the chaser's own navigated state, J2000. Double
    ** precision — a float can't hold an orbit radius to better than ~0.5 m. */
    double GpsTime_s;    /* TT seconds since J2000 epoch of the fix                     */
    double GpsPos_I[3];  /* antenna-corrected CoM position (m)                          */
    double GpsVel_I[3];  /* CoM velocity (m/s)                                          */

    /* ISS proximity-link broadcast (v6): the station's own GPS state vector and
    ** attitude, as the ISS navigates it (so it carries the ISS's errors). */
    double IssTime_s;    /* TT seconds since J2000 epoch the state applies at           */
    double IssPos_I[3];  /* ISS CoM position, J2000 (m)                                 */
    double IssVel_I[3];  /* ISS CoM velocity, J2000 (m/s)                               */
    float  IssQuat[4];   /* q_I_T, ISS structural attitude in J2000 (x, y, z, w)        */

    /* Docking camera (v8): where its image processor finds the known features on
    ** the target port, camera frame, optical axis +Z. Directions, not a position:
    ** what they are worth follows from the geometry. */
    float  CamXY[SIMLINK_CAM_FEATURES][2]; /* x/z, y/z of feature i; 0 if not seen    */
    uint32 CamMask;                        /* bit i = feature i seen this cycle       */
    uint32 CamSpare;
} SIMLINK_SimState_t;

/*
** THRUSTER_CMD payload — valve on-times computed by the cFS RCS app (allocation +
** PWM). Every thruster opens at the start of the cycle and closes after its own
** on-time; the sim's Draco model produces thrust while the valve is open.
*/
typedef struct
{
    uint32 NumThrusters;                     /* SIMLINK_NUM_THRUSTERS             */
    int32  GncPhase;                         /* GNC_Phase_t, for HUD display      */
    float  OnTime_s[SIMLINK_NUM_THRUSTERS];  /* 0 = closed this cycle             */
    uint32 MechCmd;                          /* SIMLINK_MECH_CMD_* (v7)           */
    uint32 IsolMask;                         /* bit i = thruster i's isolation
                                             ** valve closed (v9)                 */
} SIMLINK_ThrusterCmd_t;

#define SIMLINK_SIM_STATE_FRAME_BYTES \
    (sizeof(SIMLINK_Header_t) + sizeof(SIMLINK_SimState_t) + sizeof(SIMLINK_Trailer_t))
#define SIMLINK_THRUSTER_CMD_FRAME_BYTES \
    (sizeof(SIMLINK_Header_t) + sizeof(SIMLINK_ThrusterCmd_t) + sizeof(SIMLINK_Trailer_t))

CompileTimeAssert(sizeof(SIMLINK_Header_t) == 24, SimLink_HeaderLayoutChanged);
CompileTimeAssert(sizeof(SIMLINK_Trailer_t) == 4, SimLink_TrailerLayoutChanged);
CompileTimeAssert(sizeof(SIMLINK_SimState_t) == 304, SimLink_SimStateLayoutChanged);
CompileTimeAssert(offsetof(SIMLINK_SimState_t, GpsTime_s) == 104, SimLink_GpsBlockMoved);
CompileTimeAssert(offsetof(SIMLINK_SimState_t, IssQuat) == 216, SimLink_IssBlockMoved);
CompileTimeAssert(offsetof(SIMLINK_SimState_t, CamXY) == 232, SimLink_CamBlockMoved);
CompileTimeAssert(sizeof(SIMLINK_ThrusterCmd_t) == 80, SimLink_ThrusterCmdLayoutChanged);

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR. */
static inline uint16 SIMLINK_Crc16(const uint8 *Data, uint32 Len)
{
    uint16 Crc = 0xFFFF;
    uint32 i;
    int    b;

    for (i = 0; i < Len; i++)
    {
        Crc ^= (uint16)((uint16)Data[i] << 8);
        for (b = 0; b < 8; b++)
        {
            Crc = (Crc & 0x8000) ? (uint16)((Crc << 1) ^ 0x1021) : (uint16)(Crc << 1);
        }
    }
    return Crc;
}

#endif /* SIMLINK_ICD_H */
