// SPDX-License-Identifier: Apache-2.0
// The parts of the console page that need no browser: what a key does with the
// 3D view focused (ground/viewer/keys.js), the 3D box's saved setting
// (ground/web/console/view3d.js) and the scenario texts (scenario.js).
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
