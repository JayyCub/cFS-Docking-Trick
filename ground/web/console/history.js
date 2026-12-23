// SPDX-License-Identifier: Apache-2.0
// Telemetry history: numeric values as timestamped samples, text states as
// a list of changes. Shared by the tiles, the charts and the detail window.

export const HISTORY_MAX = 3000;     // 10 min of 5 Hz samples
export const SPARK_SAMPLES = 150;    // 30 s of 5 Hz samples
export const samples = {};           // key -> [{t, v}]
export const changes = {};           // tile id -> [{t, clock, value, sev}]

// The time base of every sample and change: simulation time from GNC STATE
// (SimTime_s), so charts read in mission seconds however fast the sim runs.
export const clock = { sim: null };
export const nowS = () => clock.sim ?? 0;

// Returns true when time went backwards (a new run): history is cleared,
// since samples from the old run would plot on top of the new one.
export function setSimTime(t) {
  const restarted = clock.sim !== null && t < clock.sim - 0.5;
  if (restarted) {
    for (const k in samples) delete samples[k];
    for (const k in changes) delete changes[k];
  }
  clock.sim = t;
  return restarted;
}

export function pushSample(key, v, t) {
  const h = samples[key] ||= [];
  h.push({ t, v });
  if (h.length > HISTORY_MAX) h.shift();
}
