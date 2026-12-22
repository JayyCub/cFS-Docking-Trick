// Telemetry history: numeric values as timestamped samples, text states as
// a list of changes. Shared by the tiles, the charts and the detail window.

export const HISTORY_MAX = 3000;     // 10 min of 5 Hz samples
export const SPARK_SAMPLES = 150;    // 30 s of 5 Hz samples
export const samples = {};           // key -> [{t, v}]
export const changes = {};           // tile id -> [{t, clock, value, sev}]
export const nowS = () => performance.now() / 1000;

export function pushSample(key, v, t) {
  const h = samples[key] ||= [];
  h.push({ t, v });
  if (h.length > HISTORY_MAX) h.shift();
}
