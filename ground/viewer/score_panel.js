// SPDX-License-Identifier: Apache-2.0
// Draws score.js: the live aid while the crew flies, and the scorecard after
// contact. Used by viewer.js on live pages only, never in a replay.

import { FlightTracker, addBest, aidRows, formatLimit, formatValue, loadBest, scoreContact } from './score.js';
import { formatTime } from './replay.js';

const MARKS = { ok: '✓ within', high: '✗ over', low: '✗ under', none: 'not judged' };
const CLASS = { ok: 'ok', high: 'bad', low: 'bad', none: 'warn' };

function element(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  el.append(...children);
  return el;
}

// localStorage, or nothing where even asking for it throws
function storage() {
  try { return window.localStorage; } catch { return null; }
}

// -> { update(msg), disconnected() }, fed from the truth stream
export function startScore() {
  const tracker = new FlightTracker();
  let limits = null, shownId = null, drawn = '';
  fetch('limits.json').then((r) => r.json()).then((j) => { limits = j; }).catch(() => {});

  const aid = element('div', { id: 'aid', class: 'panel', role: 'group', 'aria-label': 'Manual docking aid, against the contact limits' });
  const cells = [];
  const toggle = element('button', { type: 'button', id: 'score-btn', 'aria-expanded': 'false', 'aria-controls': 'score' }, 'score');
  const close = element('button', { type: 'button', id: 'score-close', 'aria-label': 'Close the scorecard (Escape)' }, 'close');
  const title = element('h3', { id: 'score-title' }, 'Manual docking');
  const body = element('div');
  const card = element('div', { id: 'score', class: 'panel', role: 'dialog', 'aria-labelledby': 'score-title', tabindex: '0' },
    element('div', { class: 'head' }, title, close), body);
  // read out on its own: the card does not take the focus from whoever is typing
  const say = element('p', { id: 'score-say', role: 'status' });
  aid.hidden = toggle.hidden = card.hidden = true;
  document.body.append(aid, card, say);
  document.getElementById('top').append(toggle);

  const show = (on) => {
    const hadFocus = card.contains(document.activeElement);
    card.hidden = !on;
    toggle.setAttribute('aria-expanded', String(on));
    if (!on && hadFocus) toggle.focus();
  };
  close.addEventListener('click', () => show(false));
  toggle.addEventListener('click', () => show(card.hidden));
  addEventListener('keydown', (e) => { if (e.key === 'Escape' && !card.hidden) show(false); });

  function drawAid(msg) {
    aid.hidden = !(tracker.flying && limits);
    if (aid.hidden) return;
    aidRows(msg, limits).forEach((row, i) => {
      if (!cells[i]) {
        cells[i] = element('span');
        aid.append(cells[i]);
      }
      const text = `${row.label} ${row.value} ${row.mark}`;
      if (cells[i].textContent === text) return;
      cells[i].textContent = text;
      cells[i].title = `limit at contact: ${row.limit}`;
      cells[i].className = CLASS[row.state];
    });
    // below the top bar, however many lines that has wrapped to
    const bar = document.getElementById('top');
    aid.style.setProperty('--below-top', `${bar.offsetTop + bar.offsetHeight + 6}px`);
  }

  function capture(result) {
    if (result.hardMateS !== null) return 'hard mate';
    return result.softCaptureS !== null ? 'soft capture' : 'not captured yet';
  }

  function drawCard(result) {
    const s = scoreContact(result.values, limits);
    const best = addBest(storage(), result, s, new Date().toISOString().slice(0, 10));
    const left = s.complete ? '' : ` on ${s.judged} of ${s.rows.length} criteria`;
    const headline = `${s.verdict}${left}: score ${s.score ?? '—'}, grade ${s.grade}`;
    const rows = s.rows.map((r) => element('tr', { class: CLASS[r.state] },
      element('th', { scope: 'row' }, r.label, element('small', {}, formatLimit(r))),
      element('td', {}, formatValue(r.value, r)),
      element('td', {}, MARKS[r.state]),
      element('td', {}, r.state === 'none' ? '—' : `${r.points.toFixed(1)}/${r.weight}`)));
    const head = element('tr', {}, ...['at contact', 'measured', 'result', 'points'].map((h) => element('th', { scope: 'col' }, h)));
    const angle = result.angleDeg === null ? '' : `Total port angle ${result.angleDeg.toFixed(2)} deg. `;
    const flown = result.flyingS === null
      ? 'Flying time and propellant: not known, the takeover was not seen.'
      : `Since takeover: ${formatTime(result.flyingS)} flown, ` +
        `${result.propKg === null ? 'propellant not known' : `${result.propKg.toFixed(2)} kg propellant`}.`;
    body.replaceChildren(
      element('p', { class: `verdict ${s.verdict === 'PASS' ? 'ok' : 'bad'}` }, headline),
      ...(s.reasons.length ? [element('p', { class: 'bad' }, `Outside limits: ${s.reasons.join('; ')}.`)] : []),
      element('table', {}, element('thead', {}, head), element('tbody', {}, ...rows)),
      element('p', {}, flown),
      element('p', {}, `${angle}Docking: ${capture(result)}.`),
      element('h3', {}, 'Best scores (this browser)'),
      best.length
        ? element('ol', {}, ...best.map((e) => element('li', e.id === result.id ? { 'aria-current': 'true' } : {},
          `${e.score} ${e.grade}, ${e.date}` +
          `${Number.isFinite(e.propKg) ? `, ${e.propKg.toFixed(2)} kg` : ''}${e.id === result.id ? ' (this one)' : ''}`)))
        : element('p', {}, 'None yet. Only passes judged on every criterion are kept.'));
    if (result.id !== shownId) say.textContent = `Scorecard. ${headline}. Escape closes it.`;
  }

  function draw(msg) {
    drawAid(msg);
    const result = tracker.result;
    if (!result || !limits) {
      if (!result && shownId !== null) {            // a new flight
        shownId = null;
        drawn = say.textContent = '';
        show(false);
        toggle.hidden = true;
      }
      return;
    }
    const key = `${result.id} ${capture(result)}`;
    if (key === drawn) return;
    drawCard(result);
    drawn = key;
    if (result.id !== shownId) {
      shownId = result.id;
      toggle.hidden = false;
      show(true);
    }
  }

  return {
    update(msg) { tracker.update(msg); draw(msg); },
    disconnected() { tracker.disconnected(); aid.hidden = true; },
  };
}
