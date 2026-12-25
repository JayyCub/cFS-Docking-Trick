// SPDX-License-Identifier: Apache-2.0
// Manual docking score: a flight the crew is flying, judged at first contact.
// No DOM here (tests/viewer/score.test.mjs); score_panel.js draws it. Ground
// only: nothing here is sent anywhere.
//
// The limits are tools/mc_verify.py's (the docking standard's initial contact
// conditions), served as limits.json. None is repeated here.
//
// Formula. Each criterion has a weight; the weights add to 100 (CRITERIA).
//   off = how far the value is from ideal, 0 at ideal and 1 at the limit
//         ideal is 0, or the middle of the band for the closing rate
//   points = weight x (1 - off / 2) inside the limits, 0 outside
//   score = 100 x points / weight of the criteria that could be judged
// So a perfect contact scores 100 and one exactly on every limit scores 50.
// Outside any limit the flight is a FAIL (grade F), whatever the score.
// Otherwise A from 90, B from 80, C from 70, else D. Propellant and flying time
// are shown but not scored: they depend on where the crew took over.
//
// Closing rate and lateral offset are latched by the sim at contact. Lateral
// rate, angles and body rates are not: they come from the last streamed frame
// before contact, and are left out if that frame is missing or too old.

export const MANUAL = 5;            // GNC phase (mission_db.PHASES)
const DOCKED = 3;
export const MAX_GAP_S = 0.5;       // oldest usable frame before contact, sim s
export const BEST_KEY = 'rpod.manualScores';
const BEST_KEPT = 5;

export const CRITERIA = [
  { field: 'contact_speed_mps', label: 'closing rate', weight: 30, digits: 3 },
  { field: 'contact_lateral_m', label: 'lateral offset', weight: 25, digits: 3 },
  { field: 'contact_lateral_rate_mps', label: 'lateral rate', weight: 15, digits: 3 },
  { field: 'contact_pitchyaw_deg', label: 'pitch/yaw angle', weight: 10, digits: 2 },
  { field: 'contact_roll_deg', label: 'roll angle', weight: 5, digits: 2 },
  { field: 'contact_pitchyaw_rate_dps', label: 'pitch/yaw rate', weight: 10, digits: 3 },
  { field: 'contact_roll_rate_dps', label: 'roll rate', weight: 5, digits: 3 },
];

const isNum = (v) => typeof v === 'number' && Number.isFinite(v);
const numbers = (a, n) => Array.isArray(a) && a.length >= n && a.slice(0, n).every(isNum);
const DEG = 180 / Math.PI;
const hypotDeg = (a) => (numbers(a, 2) ? Math.hypot(a[0], a[1]) * DEG : null);
const absDeg = (a) => (numbers(a, 3) ? Math.abs(a[2]) * DEG : null);

// The conditions that are not latched, from one streamed frame (the same
// quantities tools/run_summary.py takes from the recording).
export function frameState(m) {
  return {
    contact_lateral_rate_mps: numbers(m?.cp_vel, 2) ? Math.hypot(m.cp_vel[0], m.cp_vel[1]) : null,
    contact_pitchyaw_deg: hypotDeg(m?.att_vec),
    contact_roll_deg: absDeg(m?.att_vec),
    contact_pitchyaw_rate_dps: hypotDeg(m?.rate_cp),
    contact_roll_rate_dps: absDeg(m?.rate_cp),
  };
}

// -> 'ok' | 'low' | 'high' | 'none' (no value or no limit)
export function judge(value, limit) {
  if (!isNum(value) || !limit) return 'none';
  return value > limit.high ? 'high' : value < limit.low ? 'low' : 'ok';
}

function points(value, limit, weight) {
  const { low, high } = limit;
  const off = low > 0 ? Math.abs(value - (low + high) / 2) / ((high - low) / 2) : value / high;
  return weight * (1 - Math.min(1, off) / 2);
}

const gradeFor = (score) => (score >= 90 ? 'A' : score >= 80 ? 'B' : score >= 70 ? 'C' : 'D');

// values: {field: number or null}; limits: {field: {low, high, unit}}
export function scoreContact(values, limits) {
  const rows = CRITERIA.map((c) => {
    const limit = limits[c.field] ?? null, value = values[c.field] ?? null;
    const state = judge(value, limit);
    return { ...c, value, limit, state, points: state === 'ok' ? points(value, limit, c.weight) : 0 };
  });
  const judged = rows.filter((r) => r.state !== 'none');
  const available = judged.reduce((s, r) => s + r.weight, 0);
  const failed = judged.filter((r) => r.state !== 'ok');
  const score = available ? Math.round(100 * judged.reduce((s, r) => s + r.points, 0) / available) : null;
  const verdict = failed.length ? 'FAIL' : available ? 'PASS' : 'NOT JUDGED';
  return {
    rows, score, verdict, complete: judged.length === rows.length, judged: judged.length,
    grade: failed.length ? 'F' : available ? gradeFor(score) : '-',
    reasons: failed.map((r) => `${r.label} ${formatValue(r.value, r)} (limit ${formatLimit(r)})`),
  };
}

export function formatValue(value, row) {
  return isNum(value) ? `${value.toFixed(row.digits)} ${row.limit?.unit ?? ''}`.trim() : 'not measured';
}

export function formatLimit({ limit }) {
  if (!limit) return 'unknown';
  return limit.low > 0 ? `${limit.low} to ${limit.high} ${limit.unit}` : `max ${limit.high} ${limit.unit}`;
}

// The live aid while the crew flies: now, against the contact limits.
const AID = [
  { field: 'contact_speed_mps', label: 'closing', digits: 3, of: (m) => (isNum(m.closing) ? m.closing : null) },
  { field: 'contact_lateral_m', label: 'offset', digits: 3, of: (m) => (isNum(m.lateral) ? m.lateral : null) },
  { field: 'contact_pitchyaw_deg', label: 'tilt', digits: 1, of: (m) => frameState(m).contact_pitchyaw_deg },
  { field: 'contact_roll_deg', label: 'roll', digits: 1, of: (m) => frameState(m).contact_roll_deg },
];
const MARK = { ok: '✓ OK', high: '▲ HIGH', low: '▼ LOW', none: '— n/a' };

export function aidRows(msg, limits) {
  return AID.map((a) => {
    const value = a.of(msg), limit = limits[a.field] ?? null, state = judge(value, limit);
    // closing is the one with a lower limit, and "low" there means too slow
    return { label: a.label, state, mark: a.field === 'contact_speed_mps' && state === 'low' ? '▼ SLOW' : MARK[state],
      value: formatValue(value, { digits: a.digits, limit }), limit: formatLimit({ limit }) };
  });
}

// Follows the truth stream through one flight.
//   update(msg)   a viewer message ({connected: false} counts as a disconnect)
//   flying        the crew has it and contact has not happened
//   result        null until a flight the crew was flying makes contact, then
//                 {id, values, angleDeg, flyingS, propKg, softCaptureS, hardMateS}
export class FlightTracker {
  constructor() {
    this.reset();
    this.lost = false;
  }

  reset() {
    Object.assign(this, { last: null, before: null, takeover: null, contacted: false, result: null, flying: false });
  }

  disconnected() {
    this.lost = true;
    this.flying = false;
  }

  update(msg) {
    if (!msg || msg.connected === false) return this.disconnected();
    if (!isNum(msg.t)) return;
    // a new flight: time ran backwards, or the sim is back and nothing has touched
    if ((this.last !== null && msg.t < this.last - MAX_GAP_S) || (this.lost && msg.mech === 0)) this.reset();
    this.lost = false;
    this.last = msg.t;
    if (!isNum(msg.contact_t)) return;          // the sim does not say: nothing to judge
    if (msg.contact_t < 0) this.approach(msg);
    else {
      if (!this.contacted) this.contact(msg);
      this.flying = false;
      if (this.result) {
        const since = (t) => (isNum(t) && t >= 0 ? t - msg.contact_t : null);
        this.result.softCaptureS = since(msg.soft_capture_t);
        this.result.hardMateS = since(msg.hard_mate_t);
      }
    }
  }

  approach(msg) {
    this.flying = msg.phase === MANUAL;
    if (this.flying) {
      // taken over while we watched, or already flying when the page opened
      this.takeover ??= { t: msg.t, prop: msg.prop, seen: this.before !== null };
    } else {
      this.takeover = null;                     // GO handed back to the autopilot
    }
    this.before = msg;
  }

  contact(msg) {
    this.contacted = true;
    const before = this.before;
    // no frame before contact: the page opened late. DOCKED follows capture at once.
    if (!before || before.phase !== MANUAL || !this.takeover || ![MANUAL, DOCKED].includes(msg.phase)) return;
    const gap = msg.contact_t - before.t;
    const state = frameState(gap <= MAX_GAP_S ? before : null);
    const { seen, t, prop } = this.takeover;
    const latched = (v) => (isNum(v) ? v : null);
    this.result = {
      id: `${msg.contact_t}:${msg.contact_speed}:${msg.contact_lateral}`,
      values: { ...state, contact_speed_mps: latched(msg.contact_speed), contact_lateral_m: latched(msg.contact_lateral) },
      angleDeg: isNum(msg.contact_angle) ? msg.contact_angle * DEG : null,
      flyingS: seen ? Math.max(0, msg.contact_t - t) : null,
      propKg: seen && isNum(prop) && isNum(msg.prop) ? Math.max(0, msg.prop - prop) : null,
      softCaptureS: null,
      hardMateS: null,
    };
  }
}

// ---------------------------------------------------------------------------
// Best scores: passes with every criterion judged. storage is localStorage or
// anything like it; missing, full, blocked or damaged storage is not an error.
// ---------------------------------------------------------------------------
export function parseBest(text) {
  let list;
  try { list = JSON.parse(text); } catch { return []; }
  if (!Array.isArray(list)) return [];
  return list.filter((e) => e && isNum(e.score) && e.score >= 0 && e.score <= 100 && typeof e.grade === 'string' &&
    typeof e.id === 'string').slice(0, BEST_KEPT);
}

export function loadBest(storage) {
  try { return parseBest(storage.getItem(BEST_KEY)); } catch { return []; }
}

// -> the new list, saved if it can be. The same contact is kept once (two open
// views score it); equal scores go by propellant used.
export function addBest(storage, result, card, date) {
  const list = loadBest(storage);
  if (card.verdict !== 'PASS' || !card.complete || list.some((e) => e.id === result.id)) return list;
  const prop = (e) => (isNum(e.propKg) ? e.propKg : Infinity);
  const out = [...list, { id: result.id, score: card.score, grade: card.grade, date,
    propKg: result.propKg, flyingS: result.flyingS }]
    .sort((a, b) => b.score - a.score || (prop(a) === prop(b) ? 0 : prop(a) - prop(b)))
    .slice(0, BEST_KEPT);
  try { storage.setItem(BEST_KEY, JSON.stringify(out)); } catch { /* kept for this page only */ }
  return out;
}
