# Dragon RCS: Thruster Reference

**Where thruster data lives:**

| Role | Location |
|---|---|
| Hardware, the "real" thrusters | `sim/SIM_rpod/Modified_data/geometry.py` (`DRACO`: nozzle position in Dragon structural axes, force direction, enable), driven by the sim's `DracoRcs` model (400 N, rise and tail-off, plus a per-unit 2 % thrust and 0.3° pointing error) |
| Flight software's model of them | `fsw/apps/rcs/fsw/tables/rcs_thr_tbl.c` (`RCS.ThrTbl`), used by the cFS RCS app for allocation and PWM |

After moving or re-canting a thruster, update both. Any difference between the two is effectively a thruster-misalignment error that flight software has to fly through. `tools/check_consistency.py` fails if the count, order or enable flags differ, and reports the geometry differences.

---

## Body frame

Dragon's right-handed body frame (SimLink v6):

| Axis | Direction |
|------|-----------|
| +Z | Out the docking port, toward the ISS |
| +Y | Crew up |
| +X | Y × Z: crew left; seen from the ISS port looking back at the capsule, to your right |

Positions below are relative to the CoM flight software believes in. Corners are named by the signs of their X and Y positions.

---

## Thruster groups

There are **three thrusters per corner**, one from each group:

| Group | T# | Role |
|-------|----|------|
| **Approach** | T04–T07 | Canted forward (+Z). Pure approach engines. |
| **Brake-yaw** | T08–T11 | Canted strongly outboard and aft (−Z). Primary yaw authority. |
| **Brake-pitch** | T12–T15 | Canted outboard and aft (−Z). Primary pitch authority. |
| **Deorbit** | T00–T03 | In the nose, pushing the capsule aft (−Z). Disabled in the RCS table for proximity operations. |

---

## Per-thruster table

Generated from `rcs_thr_tbl.c`. Thrust direction is the direction the capsule is pushed. Torque is r × d per newton of thrust (N·m/N); multiply by 400 N for the Draco's nominal torque.

| # | Group | Corner | Position (x, y, z) m | Thrust direction | Torque per N (x, y, z) m | Enabled |
|---|-------|--------|---------------------|------------------|-------------------------|---------|
| T00 | Deorbit | nose | (−0.682, +0.399, +3.595) | (+0.000, +0.000, −1.000) | (−0.399, −0.682, +0.000) | no |
| T01 | Deorbit | nose | (+0.682, +0.399, +3.595) | (+0.000, +0.000, −1.000) | (−0.399, +0.682, +0.000) | no |
| T02 | Deorbit | nose | (+0.682, −0.399, +3.595) | (+0.000, +0.000, −1.000) | (+0.399, +0.682, +0.000) | no |
| T03 | Deorbit | nose | (−0.682, −0.399, +3.595) | (+0.000, +0.000, −1.000) | (+0.399, −0.682, +0.000) | no |
| T04 | Approach | −X +Y | (−1.104, +1.656, +0.640) | (+0.224, −0.500, +0.837) | (+1.705, +1.067, +0.181) | yes |
| T05 | Approach | +X +Y | (+1.104, +1.656, +0.640) | (−0.224, −0.500, +0.837) | (+1.705, −1.067, −0.181) | yes |
| T06 | Approach | +X −Y | (+1.104, −1.656, +0.640) | (−0.224, +0.500, +0.837) | (−1.705, −1.067, +0.181) | yes |
| T07 | Approach | −X −Y | (−1.104, −1.656, +0.640) | (+0.224, +0.500, +0.837) | (−1.705, +1.067, −0.181) | yes |
| T08 | Brake-yaw | −X +Y | (−0.869, +1.769, +0.710) | (+0.707, +0.000, −0.707) | (−1.251, −0.113, −1.251) | yes |
| T09 | Brake-yaw | +X +Y | (+0.869, +1.769, +0.710) | (−0.707, +0.000, −0.707) | (−1.251, +0.113, +1.251) | yes |
| T10 | Brake-yaw | +X −Y | (+0.869, −1.769, +0.710) | (−0.707, +0.000, −0.707) | (+1.251, +0.113, −1.251) | yes |
| T11 | Brake-yaw | −X −Y | (−0.869, −1.769, +0.710) | (+0.707, +0.000, −0.707) | (+1.251, −0.113, +1.251) | yes |
| T12 | Brake-pitch | −X +Y | (−1.038, +1.600, +0.951) | (−0.433, −0.500, −0.750) | (−0.724, −1.190, +1.211) | yes |
| T13 | Brake-pitch | +X +Y | (+1.038, +1.600, +0.951) | (+0.433, −0.500, −0.750) | (−0.724, +1.190, −1.211) | yes |
| T14 | Brake-pitch | +X −Y | (+1.038, −1.600, +0.951) | (+0.433, +0.500, −0.750) | (+0.724, +1.190, +1.211) | yes |
| T15 | Brake-pitch | −X −Y | (−1.038, −1.600, +0.951) | (−0.433, +0.500, −0.750) | (+0.724, −1.190, −1.211) | yes |

---

## How firings are chosen

No thruster combinations are hard-coded anywhere. Each GNC cycle the cFS RCS app:

1. Takes GNC's requested impulse: linear P (N·s) and angular L (N·m·s), body frame.
2. Solves **non-negative least squares** for per-thruster impulses J ≥ 0. The columns are each thruster's unit-thrust [direction; position × direction]. Thrusters are push-only, so solving with the constraint keeps the cancellation between thrusters exact. When a request is infeasible it returns the closest achievable impulse.
3. Sets each on-time to J ÷ 400 N. If any on-time would exceed `MaxOnTime_s` (0.19 s), it scales the **whole** solution down, preserving direction.
4. Enforces the minimum impulse bit (`MinOnTime_s` = 20 ms, 8 N·s). Pulses of at least half the bit are rounded up to it; smaller ones are dropped.

Because each group is canted, pure translations need several groups firing for different lengths of time. For example, pure +Z uses T04–T07 equally; pure −Z uses the brake groups; lateral moves mix both, with on-times picked so the torques cancel. RCS HK reports `SaturatedCount`, `MinImpulseDrops/Rounds`, `LastResidualNorm` and `LastFiredMask` for every request.

---

## History

The geometry was extracted from the Unity scene on 2026-09-26 (after a cant fix on 2026-07-25) in Unity's left-handed body frame, and carried into the right-handed frame in December 2026 by negating every X component of position and direction. Thruster numbering and groups did not change.

## Open items

- Verify the cant angles against published Dragon 2 photographs and diagrams.
- Priority allocation: attitude before translation when a request saturates (today the whole solution scales uniformly).
