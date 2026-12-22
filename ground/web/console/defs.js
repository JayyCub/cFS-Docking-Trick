// SPDX-License-Identifier: Apache-2.0
// The ground's mission database (ground/mission_db.py, served as /defs.json):
// command dictionary, enumerations and the flight software's own limits.
// Loaded once, before any module that needs it runs.

export const DEFS = await fetch('/defs.json').then(r => r.json());
export const LIMITS = DEFS.limits;

// Max closing speed at a range: the FSW approach envelope, interpolated the
// way GNC_APP_ProfileLimit does it.
export function envelopeLimit(range) {
  const r = LIMITS.envelope_range_m, v = LIMITS.envelope_max_close_ms;
  if (range <= r[0]) return v[0];
  for (let i = 1; i < r.length; i++) {
    if (range <= r[i]) return v[i - 1] + (range - r[i - 1]) / (r[i] - r[i - 1]) * (v[i] - v[i - 1]);
  }
  return v[v.length - 1];
}

// Lateral offset the approach cone allows at a range (GNC's InCorridor test).
export function coneAllowedLateral(range) {
  return Math.max(range * Math.tan(LIMITS.cone_half_angle_deg * Math.PI / 180), LIMITS.cone_min_lateral_m);
}

// Closing-speed bar scale: a little past the fastest the envelope allows
export const CLOSING_BAR_MAX = Math.max(...LIMITS.envelope_max_close_ms) * 1.1;
