// SPDX-License-Identifier: Apache-2.0
// The parts of the console page that need no browser: what a key does with the
// 3D view focused (ground/viewer/keys.js), the 3D box's saved setting
// (ground/web/console/view3d.js), the scenario texts (scenario.js) and the
// thruster-failure panel (thrusters.js).
// Needs Node 20+; nothing to install.
//
//   node --test tests/viewer/console_ui.test.mjs

import assert from 'node:assert/strict';
import { register } from 'node:module';
import { describe, it } from 'node:test';

const ground = new URL('../../ground/', import.meta.url).href;
// there is no "type": "module" for the pages, so Node has to be told
register(`data:text/javascript,${encodeURIComponent(`
export async function resolve(spec, context, next) {
  const found = await next(spec, context);
  return found.url.startsWith(${JSON.stringify(ground)}) ? { ...found, format: 'module' } : found;
}`)}`);

const { routeKey } = await import(`${ground}viewer/keys.js`);
const { parsePrefs } = await import(`${ground}web/console/view3d.js`);
const { barText, blockedReason, CANNOT_RESTART } = await import(`${ground}web/console/scenario.js`);
const thr = await import(`${ground}web/console/thrusters.js`);

const key = (k, mods = {}) => ({ key: k, ctrlKey: false, metaKey: false, altKey: false, ...mods });

describe('keys on the full-page viewer', () => {
  it('flies, switches camera and shows geometry', () => {
    for (const [k, to] of [['w', 'stick'], ['a', 'stick'], ['ArrowUp', 'stick'], ['Escape', 'stick'],
      ['1', 'camera'], ['5', 'camera'], ['6', 'stick'], ['g', 'debug'], ['G', 'debug']]) {
      assert.equal(routeKey(key(k)), to, k);
    }
  });
});

describe('keys on the viewer inside the console', () => {
  it('gives the letters to the console until the hand controllers are taken', () => {
    for (const k of ['g', 'h', 'a', 'n', 'r', 'f', 't', 'w', 'G']) {
      assert.equal(routeKey(key(k), { embed: true }), 'console', k);
    }
    assert.equal(routeKey(key('2'), { embed: true }), 'camera');
    for (const k of ['ArrowUp', 'Escape', 'Enter', ' ', 'Tab']) {
      assert.equal(routeKey(key(k), { embed: true }), 'ignore', k);
    }
  });
  it('leaves browser shortcuts alone', () => {
    for (const mod of ['ctrlKey', 'metaKey', 'altKey']) {
      assert.equal(routeKey(key('a', { [mod]: true }), { embed: true }), 'ignore', mod);
    }
  });
  it('once taken, never passes a key to the console; Esc releases', () => {
    const armed = { embed: true, armed: true };
    for (const k of ['a', 'h', 'r', 'f', 'w', 'ArrowLeft']) assert.equal(routeKey(key(k), armed), 'stick', k);
    assert.equal(routeKey(key('g'), armed), 'debug');
    assert.equal(routeKey(key('Escape'), armed), 'release');
  });
});

describe('the saved 3D view setting', () => {
  it('shows the view on a first visit, except on a narrow screen', () => {
    assert.deepEqual(parsePrefs(null, false), { shown: true, size: 'm', at: 0 });
    assert.deepEqual(parsePrefs(null, true), { shown: false, size: 'm', at: 0 });
  });
  it('keeps a saved choice on any screen', () => {
    const saved = JSON.stringify({ shown: false, size: 'l', at: 2 });
    assert.deepEqual(parsePrefs(saved, false), { shown: false, size: 'l', at: 2 });
    assert.equal(parsePrefs('{"shown":true}', true).shown, true);
  });
  it('falls back field by field on anything damaged', () => {
    for (const bad of ['', 'nope', '3', 'null', '[]', '{"shown":"yes","size":"xl","at":-1}', '{"size":"toString"}']) {
      assert.deepEqual(parsePrefs(bad, false), { shown: true, size: 'm', at: 0 }, bad);
    }
  });
});

describe('scenario texts', () => {
  const data = {
    scenarios: [{ name: 'nominal', title: 'Nominal', expect: 'dock' }, { name: 'gps', title: 'GPS out', expect: 'abort' }],
    current: 'gps', can_restart: true, pending: false,
  };
  it('names the flight and how it should end', () => {
    assert.equal(barText(data, null), 'Scenario: GPS out (expected to abort)');
    assert.equal(barText(data, { name: 'nominal' }), 'Restarting with Nominal');
    assert.equal(barText({ ...data, current: null }, null), 'Scenario: not started yet');
    assert.equal(barText({ ...data, current: null, can_restart: false }, null), 'Scenario: not known to this console');
    assert.equal(barText(null, null), 'Scenario: loading');
  });
  it('says why it cannot restart', () => {
    assert.equal(blockedReason(data, null), '');
    assert.equal(blockedReason({ ...data, can_restart: false }, null), CANNOT_RESTART);
    assert.match(blockedReason(data, { name: 'gps' }), /under way/);
    assert.match(blockedReason({ ...data, pending: true }, null), /under way/);
    assert.match(blockedReason(null, null), /not loaded/);
  });
});

// Enough of a page for initThrusters(): elements, events, fetch and timers.
function fakePage(state) {
  class El {
    constructor() { Object.assign(this, { children: [], dataset: {}, attrs: {}, on: {}, classes: new Set(), textContent: '' }); }
    get classList() { return { toggle: (c, v) => (v ? this.classes.add(c) : this.classes.delete(c)) }; }
    append(...c) { this.children.push(...c); }
    setAttribute(k, v) { this.attrs[k] = v; }
    addEventListener(type, fn) { this.on[type] = fn; }
  }
  const ids = {}, posts = [], timers = [], saved = {};
  const stubs = {
    document: { getElementById: (id) => ids[id] ??= new El(), createElement: () => new El() },
    fetch: async (url, opts) => {
      if (opts.method === 'POST') { posts.push([url, opts.body]); return { ok: true, json: async () => ({ status: 'OK' }) }; }
      return { ok: true, json: async () => structuredClone(state) };
    },
    setInterval: (fn) => { timers.push(fn); },
    setTimeout: (fn) => { fn(); },
  };
  for (const k in stubs) { saved[k] = globalThis[k]; globalThis[k] = stubs[k]; }
  const settle = () => new Promise((r) => setImmediate(r));
  const row = (name) => ids['thr-groups'].children.flatMap((g) => g.children).find((r) => r.children[0]?.textContent === name);
  return { ids, posts, settle, row, poll: async () => { timers[0](); await settle(); }, restore: () => Object.assign(globalThis, saved) };
}

// Verifies: GND-008 (thruster panel: locked at first, sends, shows what the simulation reports)
describe('the thruster-failure panel', () => {
  const sim = (health = {}, enabled = {}) => ({
    connected: true,
    rcs_health: Array.from({ length: 16 }, (_, i) => health[i] ?? 1),
    rcs_enabled: Array.from({ length: 16 }, (_, i) => enabled[i] ?? (i < 4 ? 0 : 1)),
  });
  it('covers every thruster once', () => {
    assert.deepEqual(thr.GROUPS.flatMap(g => g.ids).sort((a, b) => a - b), [...Array(16).keys()]);
  });
  it('sums up what is degraded', () => {
    assert.equal(thr.degradedText(sim()), '');
    assert.equal(thr.degradedText(sim({ 4: 0 })), '1 thruster degraded: T04 dead');
    assert.equal(thr.degradedText(sim({ 4: 0, 9: 0.7 }, { 12: 0 })),
      '3 thrusters degraded: T04 dead, T09 70 %, T12 failed by scenario');
    assert.equal(thr.degradedText({ connected: false }), '');
  });
  it('says why nothing can be set', () => {
    assert.equal(thr.unavailable(sim()), '');
    assert.match(thr.unavailable(null), /not connected/);
    assert.match(thr.unavailable({ ...sim({ 4: 0 }), connected: false }), /not connected/);
    assert.match(thr.unavailable({ connected: true, rcs_health: Array(16).fill(null) }), /Rebuild/);
  });
  it('takes a thruster out of use by command, locked or not, once flight software reports', async () => {
    const page = fakePage(sim()), sent = [];
    try {
      const panel = thr.initThrusters((...a) => sent.push(a));
      await page.settle();
      const [use, valve] = page.row('T08').children.slice(4);
      assert.ok(valve.disabled && use.disabled);                                     // no RCS telemetry yet
      const report = (outOfUse, weak = [], stuckOpen = [], isolated = []) => panel.reported({ outOfUse, weak, stuckOpen, isolated, percent: Array.from({ length: 16 }, (_, i) => (i === 8 ? 3 : 100)) });
      report([]);
      assert.ok(!use.disabled && use.textContent === 'Stop using');
      use.on.click();
      assert.equal(use.textContent, 'Stop using');                 // changes only when reported
      report([], [8]);
      assert.equal(page.ids['thr-degraded'].textContent, 'Flight software found weak: T08 (3 %)');
      report([], [8], [9]);
      assert.equal(page.ids['thr-degraded'].textContent, 'Flight software found stuck open: T09; weak: T08 (3 %)');
      report([], [8]);
      assert.equal(page.row('T08').dataset.found, 'weak');
      report([8]);
      assert.equal(use.textContent, 'Use again');
      assert.equal(page.ids['thr-degraded'].textContent, 'Out of use: T08');
      use.on.click();
      assert.deepEqual(sent, [['RCS_THRUSTER_OUT', 8], ['RCS_THRUSTER_IN', 8]]);
      sent.length = 0;
      assert.ok(!valve.disabled && valve.textContent === 'Close valve');
      valve.on.click();
      report([], [], [], [8]);
      assert.equal(page.ids['thr-degraded'].textContent, 'Isolation valve closed: T08');
      assert.equal(page.row('T08').dataset.use, 'out');
      assert.equal(valve.textContent, 'Open valve');
      valve.on.click();
      assert.deepEqual(sent, [['RCS_ISOLATE', 8], ['RCS_DEISOLATE', 8]]);
      assert.deepEqual(page.posts, []);                            // never the simulation
    } finally {
      page.restore();
    }
  });
  it('starts locked, sends one thruster at a time, and shows the reported value', async () => {
    const state = sim({ 9: 0.7 }), page = fakePage(state);
    try {
      thr.initThrusters();
      await page.settle();
      const [, slider, text, kill] = page.row('T04').children;
      assert.ok(slider.disabled && kill.disabled && page.ids['thr-restore'].disabled);
      assert.match(page.ids['thr-note'].textContent, /^Locked/);
      assert.equal(page.row('T09').children[2].textContent, '70 %, weak');
      assert.equal(page.row('T00').children.length, 2);            // no slider, no button

      page.ids['thr-lock'].on.click();
      assert.ok(!slider.disabled && !kill.disabled);
      assert.match(page.ids['thr-note'].textContent, /ARMED/);

      slider.value = '40';
      slider.on.input();
      await page.poll();
      assert.equal(slider.value, '40');                            // a report does not pull it back
      assert.deepEqual(page.posts, []);                            // sent on release only
      slider.on.change();
      await page.settle();
      assert.deepEqual(page.posts, [['/viewer/thrusters', '{"thruster":4,"percent":40}']]);
      assert.equal(text.textContent, '100 %, healthy');            // the simulation did not take it
      kill.on.click();
      state.rcs_health[4] = 0;
      await page.settle();
      assert.equal(page.posts[1][1], '{"thruster":4,"percent":0}');
      assert.equal(text.textContent, '0 %, dead');

      page.ids['thr-lock'].on.click();                             // locking undoes nothing
      assert.equal(page.posts.length, 2);
      assert.equal(page.ids['thr-degraded'].textContent, '2 thrusters degraded: T04 dead, T09 70 %');
      page.ids['thr-lock'].on.click();
      page.ids['thr-restore'].on.click();
      assert.equal(page.posts[2][1], '{"restore":true}');

      state.connected = false;
      await page.poll();
      assert.ok(slider.disabled && page.ids['thr-restore'].disabled);
      assert.match(page.ids['thr-note'].textContent, /not connected/);
    } finally {
      page.restore();
    }
  });
});
