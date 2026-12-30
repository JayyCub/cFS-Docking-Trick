// SPDX-License-Identifier: Apache-2.0
// The manual docking score (ground/viewer/score.js). The limits are read from
// the console bridge, so none is repeated here. Needs Node 20+ and Python 3.
//
//   node --test tests/viewer/score.test.mjs

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { register } from 'node:module';
import { describe, it } from 'node:test';
import { fileURLToPath } from 'node:url';

const ground = new URL('../../ground/', import.meta.url).href;
register(`data:text/javascript,${encodeURIComponent(`
export async function resolve(spec, context, next) {
  const found = await next(spec, context);
  return found.url.startsWith(${JSON.stringify(ground)}) ? { ...found, format: 'module' } : found;
}`)}`);

const S = await import(`${ground}viewer/score.js`);
const LIMITS = JSON.parse(execFileSync('python3', ['-c',
  'import json, viewer_bridge; print(json.dumps(viewer_bridge.contact_limits()))'],
{ cwd: fileURLToPath(ground), encoding: 'utf8' }));

const RAD = Math.PI / 180;
const MID = (LIMITS.contact_speed_mps.low + LIMITS.contact_speed_mps.high) / 2;
const perfect = () => Object.fromEntries(S.CRITERIA.map((c) => [c.field, c.field === 'contact_speed_mps' ? MID : 0]));

// One viewer message. Before contact: contact_t -1.
function frame(t, over = {}) {
  return { connected: true, t, phase: S.MANUAL, mech: 0, prop: 10, contact_t: -1, contact_speed: 0, contact_lateral: 0,
    contact_angle: 0, soft_capture_t: -1, hard_mate_t: -1, closing: MID, lateral: 0.02, cp_vel: [0.006, 0.008, -MID],
    att_vec: [1 * RAD, 0, -2 * RAD], rate_cp: [0, 0.05 * RAD, 0.02 * RAD], ...over };
}
const touch = (t, over = {}) => frame(t, { mech: 1, contact_t: t - 0.02, contact_speed: MID, contact_lateral: 0.02,
  contact_angle: 2 * RAD, cp_vel: [9, 9, 9], att_vec: [1, 1, 1], rate_cp: [1, 1, 1], ...over });

// autopilot, takeover at t = 100 with 6 kg used, contact at t = 160
function flown(over = {}) {
  const tr = new S.FlightTracker();
  tr.update(frame(99.95, { phase: 2, prop: 6 }));
  tr.update(frame(100, { prop: 6 }));
  tr.update(frame(159.95, { prop: 8 }));
  tr.update(touch(160, { prop: 8.5, ...over }));
  return tr;
}

describe('the score', () => {
  it('has weights that add to 100 and a limit for every criterion', () => {
    assert.equal(S.CRITERIA.reduce((s, c) => s + c.weight, 0), 100);
    for (const c of S.CRITERIA) assert.ok(LIMITS[c.field], c.field);
  });
  it('gives a perfect contact 100 and an A', () => {
    const s = S.scoreContact(perfect(), LIMITS);
    assert.deepEqual([s.score, s.grade, s.verdict, s.complete, s.reasons], [100, 'A', 'PASS', true, []]);
  });
  it('passes a contact exactly on every limit, with half the points', () => {
    for (const end of ['low', 'high']) {
      const values = Object.fromEntries(S.CRITERIA.map((c) => [c.field, LIMITS[c.field][c.field === 'contact_speed_mps' ? end : 'high']]));
      const s = S.scoreContact(values, LIMITS);
      assert.deepEqual([s.score, s.grade, s.verdict], [50, 'D', 'PASS'], end);
    }
  });
  it('fails each limit on its own, says why, and still shows the points', () => {
    const cases = S.CRITERIA.map((c) => [c, LIMITS[c.field].high * 1.01]);
    cases.push([S.CRITERIA[0], LIMITS.contact_speed_mps.low * 0.99]);
    for (const [c, value] of cases) {
      const s = S.scoreContact({ ...perfect(), [c.field]: value }, LIMITS);
      assert.deepEqual([s.verdict, s.grade, s.score], ['FAIL', 'F', 100 - c.weight], c.field);
      assert.equal(s.reasons.length, 1);
      assert.ok(s.reasons[0].startsWith(c.label), s.reasons[0]);
    }
  });
  it('leaves out what is missing, and says so', () => {
    const s = S.scoreContact({ ...perfect(), contact_roll_deg: null, contact_lateral_rate_mps: undefined }, LIMITS);
    assert.deepEqual([s.verdict, s.score, s.complete, s.judged], ['PASS', 100, false, 5]);
    assert.equal(S.formatValue(null, s.rows[4]), 'not measured');
    const none = S.scoreContact({}, LIMITS);
    assert.deepEqual([none.verdict, none.score, none.grade], ['NOT JUDGED', null, '-']);
  });
});

// Verifies: GND-009 (manual docking score: when there is one)
describe('following a flight', () => {
  it('scores a flight the crew was flying, from the frame before contact', () => {
    const tr = flown();
    const r = tr.result;
    assert.ok(Math.abs(r.values.contact_lateral_rate_mps - 0.01) < 1e-12);
    assert.ok(Math.abs(r.values.contact_pitchyaw_deg - 1) < 1e-9);
    assert.ok(Math.abs(r.values.contact_roll_deg - 2) < 1e-9);
    assert.ok(Math.abs(r.values.contact_pitchyaw_rate_dps - 0.05) < 1e-9);
    assert.ok(Math.abs(r.values.contact_roll_rate_dps - 0.02) < 1e-9);
    assert.equal(r.values.contact_speed_mps, MID);
    assert.ok(Math.abs(r.flyingS - 59.98) < 1e-9);
    assert.equal(r.propKg, 2.5);
    assert.equal(tr.flying, false);
    assert.equal(S.scoreContact(r.values, LIMITS).verdict, 'PASS');
  });
  it('is flying only in MANUAL before contact', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(1, { phase: 2 }));
    assert.equal(tr.flying, false);
    tr.update(frame(2));
    assert.equal(tr.flying, true);
  });
  it('follows the capture after contact without judging again', () => {
    const tr = flown();
    const { values } = tr.result;
    tr.update(touch(170, { phase: 3, mech: 4, contact_t: 159.98, soft_capture_t: 161.98, hard_mate_t: 169.98, contact_speed: MID }));
    assert.equal(tr.result.values, values);
    assert.ok(Math.abs(tr.result.softCaptureS - 2) < 1e-9 && Math.abs(tr.result.hardMateS - 10) < 1e-9);
  });
  it('counts a contact whose frame already says DOCKED', () => {
    assert.ok(flown({ phase: 3 }).result);
  });
  it('gives no score when the autopilot flew the contact', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(1));
    tr.update(frame(2, { phase: 2 }));       // GO: handed back
    tr.update(touch(2.05, { phase: 2 }));
    assert.equal(tr.result, null);
  });
  it('restarts the takeover after GO', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(1, { phase: 2 }));
    tr.update(frame(2, { prop: 1 }));
    tr.update(frame(3, { phase: 1 }));
    tr.update(frame(50, { prop: 4 }));
    tr.update(touch(50.05, { prop: 4.5 }));
    assert.ok(Math.abs(tr.result.flyingS - 0.03) < 1e-9);
    assert.equal(tr.result.propKg, 0.5);
  });
  it('invents nothing for a page opened after contact', () => {
    const tr = new S.FlightTracker();
    tr.update(touch(200));
    tr.update(touch(200.05));
    assert.equal(tr.result, null);
  });
  it('does not guess the takeover when the page opened during manual flight', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(150));
    tr.update(touch(150.05));
    assert.ok(tr.result);
    assert.deepEqual([tr.result.flyingS, tr.result.propKg], [null, null]);
  });
  it('leaves out the unlatched conditions if the last frame is too old', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(1));
    tr.update(touch(1 + 2 * S.MAX_GAP_S));
    const s = S.scoreContact(tr.result.values, LIMITS);
    assert.equal(s.judged, 2);
  });
  it('gives nothing where the sim does not report contact', () => {
    const tr = new S.FlightTracker();
    tr.update(frame(1, { contact_t: null }));
    tr.update(frame(2, { contact_t: undefined, mech: 1 }));
    assert.equal(tr.result, null);
  });
  it('clears for a new flight: time backwards, or back and stowed', () => {
    let tr = flown();
    tr.update(frame(0.5, { phase: 0 }));
    assert.equal(tr.result, null);
    tr = flown();
    tr.update({ connected: false });
    tr.update(frame(500, { phase: 0 }));
    assert.equal(tr.result, null);
  });
  it('keeps the card over a reconnect to the same docked flight', () => {
    const tr = flown();
    tr.disconnected();
    tr.update(touch(200, { phase: 3, mech: 4, contact_t: 159.98 }));
    assert.ok(tr.result);
  });
});

describe('the live aid', () => {
  it('says in words and symbols where each value stands', () => {
    const rows = S.aidRows(frame(1, { closing: 0.01, lateral: 3, att_vec: [1 * RAD, 0, 0] }), LIMITS);
    assert.deepEqual(rows.map((r) => [r.label, r.mark]),
      [['closing', '▼ SLOW'], ['offset', '▲ HIGH'], ['tilt', '✓ OK'], ['roll', '✓ OK']]);
    assert.equal(S.aidRows({}, LIMITS)[0].mark, '— n/a');
  });
});

describe('best scores', () => {
  const store = (initial) => {
    const data = new Map(initial === undefined ? [] : [[S.BEST_KEY, initial]]);
    return { getItem: (k) => data.get(k) ?? null, setItem: (k, v) => data.set(k, v) };
  };
  const card = (score, over = {}) => ({ score, grade: 'A', verdict: 'PASS', complete: true, ...over });
  it('keeps the five best, once each', () => {
    const st = store();
    [60, 90, 70, 80, 95, 50, 85].forEach((n, i) => S.addBest(st, { id: `${i}`, propKg: 1 }, card(n), '2026-01-01'));
    S.addBest(st, { id: '4' }, card(95), '2026-01-01');
    assert.deepEqual(S.loadBest(st).map((e) => e.score), [95, 90, 85, 80, 70]);
  });
  it('keeps no fail and nothing partly judged', () => {
    const st = store();
    S.addBest(st, { id: 'a' }, card(90, { verdict: 'FAIL' }), 'd');
    S.addBest(st, { id: 'b' }, card(100, { complete: false }), 'd');
    assert.deepEqual(S.loadBest(st), []);
  });
  it('survives storage that is damaged, blocked or absent', () => {
    for (const bad of ['', 'nope', '3', '{}', '[null, 1, {"score": "x"}]']) {
      assert.deepEqual(S.loadBest(store(bad)), [], bad);
    }
    const blocked = { getItem: () => { throw new Error('blocked'); }, setItem: () => { throw new Error('full'); } };
    for (const st of [blocked, null]) {
      assert.deepEqual(S.loadBest(st), []);
      assert.equal(S.addBest(st, { id: 'a' }, card(88), 'd').length, 1);
    }
  });
});
