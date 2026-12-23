// SPDX-License-Identifier: Apache-2.0
// Checks replay mode's time keeping, seeking and interpolation
// (ground/viewer/replay.js). Needs Node 20+; nothing to install.
//
//   node --test tests/viewer/replay.test.mjs

import assert from 'node:assert/strict';
import { register } from 'node:module';
import { describe, it } from 'node:test';

const viewer = new URL('../../ground/viewer/', import.meta.url).href;
// there is no "type": "module" for the viewer, so Node has to be told
register(`data:text/javascript,${encodeURIComponent(`
export async function resolve(spec, context, next) {
  const found = await next(spec, context);
  return found.url.startsWith(${JSON.stringify(viewer)}) ? { ...found, format: 'module' } : found;
}`)}`);

const { Clock, findIndex, formatTime, sampleAt, slerp, statusLine, summaryLine } = await import(`${viewer}replay.js`);

const near = (a, b, tol = 1e-9) => {
  assert.equal(a.length, b.length);
  a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) <= tol, `[${a}] != [${b}]`));
};
const zTurn = (deg) => [0, 0, Math.sin(deg * Math.PI / 360), Math.cos(deg * Math.PI / 360)];

const rec = {
  t: [10, 10.2, 10.4],
  fields: {
    axial: [5, 4, 3],
    dragon_p: [[0, 0, 0], [2, 4, 6], [4, 8, 12]],
    dragon_q: [zTurn(0), zTurn(90), zTurn(90)],
    mech: [0, 1, 2],
    latched: [[0, 0, 0], null, [1, 1, 1]],
    extend: [0.3, null, 0.2],
    rcs: [[1, 0], [0, 1], [0, 0]],
  },
};

describe('seeking', () => {
  it('finds the sample at or before a time', () => {
    for (const [t, i] of [[0, 0], [10, 0], [10.19, 0], [10.2, 1], [10.39, 1], [10.4, 2], [99, 2]]) {
      assert.equal(findIndex(rec.t, t), i, `t = ${t}`);
    }
    assert.equal(findIndex([1], 5), 0);
  });
});

describe('interpolation', () => {
  it('blends quantities and holds states', () => {
    const m = sampleAt(rec, 10.1);
    assert.equal(m.connected, true);
    near([m.t, m.axial], [10.1, 4.5]);
    near(m.dragon_p, [1, 2, 3]);
    near(m.dragon_q, zTurn(45));
    assert.equal(m.mech, 0);
    assert.deepEqual(m.rcs, [1, 0]);
    assert.deepEqual(m.latched, [0, 0, 0]);
  });
  it('holds a value rather than blend into a missing one, and leaves a missing one out', () => {
    assert.equal(sampleAt(rec, 10.1).extend, 0.3);
    const m = sampleAt(rec, 10.3);
    assert.ok(!('latched' in m) && !('extend' in m));
    assert.ok(!('ring_disp' in m), 'a field the recording lacks stays absent');
  });
  it('clamps outside the recording', () => {
    assert.equal(sampleAt(rec, 0).axial, 5);
    assert.equal(sampleAt(rec, 99).axial, 3);
    assert.equal(sampleAt(rec, 99).t, 10.4);
  });
  it('takes the short way between quaternions', () => {
    near(slerp(zTurn(10), zTurn(30).map(x => -x), 0.5), zTurn(20));
    near(slerp(zTurn(0), zTurn(120), 0.25), zTurn(30));
    near(slerp(zTurn(5), zTurn(5.01), 0.5), zTurn(5.005), 1e-8);
  });
});

describe('clock', () => {
  it('advances by wall time times speed, only while playing', () => {
    const c = new Clock(0, 100, 5);
    c.advance(1);
    assert.equal(c.t, 0);
    c.toggle();
    c.advance(2);
    assert.equal(c.t, 10);
    c.speed = 20;
    c.advance(1);
    assert.equal(c.t, 30);
  });
  it('stops at the end and starts over from there', () => {
    const c = new Clock(2, 10, 20);
    c.play();
    c.advance(5);
    assert.deepEqual([c.t, c.playing], [10, false]);
    c.play();
    assert.deepEqual([c.t, c.playing], [2, true]);
    c.seek(-5);
    assert.equal(c.t, 2);
    c.seek(6);
    assert.deepEqual([c.t, c.playing], [6, true]);
  });
});

describe('text', () => {
  it('reads out time, state and verdict', () => {
    assert.equal(formatTime(555.72), '9:15');
    assert.equal(formatTime(-1), '0:00');
    assert.equal(statusLine({ phase: 2, axial: 3.603, closing: 0.0801 }, { 2: 'APPROACH' }),
      'APPROACH · range 3.60 m · closing 0.080 m/s');
    assert.equal(statusLine({}, {}), '');
    assert.equal(summaryLine({ docked: true, contact_speed_mps: 0.079, contact_lateral_m: 0.0069,
      contact_angle_deg: 0.92, hard_mate_t: 555.72, prop_used_kg: 18.826 }),
    'contact 0.079 m/s, 0.7 cm off, 0.9° · hard mate at 9:15 · 18.8 kg propellant');
    assert.equal(summaryLine({ docked: false }), 'did not dock');
  });
});
