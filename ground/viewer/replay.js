// SPDX-License-Identifier: Apache-2.0
// Replay mode: plays a recording made by tools/make_replay.py through the live
// viewer, in place of the sim's stream. viewer.js loads this only on a static
// replay page. The functions up to "Page controls" have no DOM or three.js in
// them (tests/viewer/replay.test.mjs).

export const SPEEDS = [1, 5, 20];
// Keys interpolated as quaternions; keys that are states, not quantities, and
// so hold their last sample. Everything else is interpolated linearly.
const QUATERNIONS = new Set(['dragon_q', 'iss_q', 'ground_q']);
const HELD = new Set(['phase', 'mech', 'engaged', 'st_head', 'latched', 'rcs', 'rcs_health']);

// Index of the last sample at or before t (0 if t is before the first).
export function findIndex(times, t) {
  let lo = 0, hi = times.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

export const lerp = (a, b, u) => a + (b - a) * u;

// Shortest-path spherical interpolation of [x, y, z, w] quaternions.
export function slerp(a, b, u) {
  let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sign = dot < 0 ? -1 : 1;
  dot *= sign;
  let wa = 1 - u, wb = u;
  if (dot < 0.9995) {
    const th = Math.acos(dot);
    wa = Math.sin((1 - u) * th) / Math.sin(th);
    wb = Math.sin(u * th) / Math.sin(th);
  }
  const q = a.map((x, i) => wa * x + wb * sign * b[i]);
  const n = Math.hypot(...q);
  return q.map(x => x / n);
}

function blend(key, a, b, u) {
  if (HELD.has(key) || b === null || u <= 0) return a;
  if (QUATERNIONS.has(key)) return slerp(a, b, u);
  return Array.isArray(a) ? a.map((x, i) => lerp(x, b[i], u)) : lerp(a, b, u);
}

// The viewer message at sim time t. A value the recording lacks at that sample
// (null) is left out, as is a field it lacks altogether.
export function sampleAt(rec, t) {
  const times = rec.t, i = findIndex(times, t), j = Math.min(i + 1, times.length - 1);
  const u = j > i ? Math.min(1, Math.max(0, (t - times[i]) / (times[j] - times[i]))) : 0;
  const msg = { connected: true, t: lerp(times[i], times[j], u) };
  for (const [key, column] of Object.entries(rec.fields)) {
    // at u = 1 (the last instant of an interval) a held value is still the earlier one
    if (column[i] !== null) msg[key] = blend(key, column[i], column[j], u);
  }
  return msg;
}

// Playback time: advances by wall time x speed while playing, stops at the end.
export class Clock {
  constructor(start, end, speed = 5) {
    Object.assign(this, { start, end, speed, t: start, playing: false });
  }
  seek(t) {
    this.t = Math.min(this.end, Math.max(this.start, t));
    if (this.t >= this.end) this.playing = false;
  }
  play() {
    if (this.t >= this.end) this.t = this.start;
    this.playing = true;
  }
  toggle() {
    if (this.playing) this.playing = false;
    else this.play();
  }
  advance(wallSeconds) {
    if (this.playing) this.seek(this.t + wallSeconds * this.speed);
  }
}

export function formatTime(s) {
  const whole = Math.max(0, Math.floor(s));
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, '0')}`;
}

// One line of what the recording says at a sample.
export function statusLine(msg, phases) {
  const parts = [];
  if (msg.phase !== undefined) parts.push(phases[msg.phase] ?? '?');
  if (msg.axial !== undefined) parts.push(`range ${msg.axial.toFixed(msg.axial < 10 ? 2 : 1)} m`);
  if (msg.closing !== undefined) parts.push(`closing ${msg.closing.toFixed(3)} m/s`);
  return parts.join(' · ');
}

export function summaryLine(run) {
  const parts = [];
  if (run.contact_speed_mps !== undefined) {
    parts.push(`contact ${run.contact_speed_mps.toFixed(3)} m/s, ${(run.contact_lateral_m * 100).toFixed(1)} cm off, ` +
      `${run.contact_angle_deg.toFixed(1)}°`);
  }
  if (run.hard_mate_t !== undefined) parts.push(`hard mate at ${formatTime(run.hard_mate_t)}`);
  else if (run.docked === false) parts.push('did not dock');
  if (run.prop_used_kg !== undefined) parts.push(`${run.prop_used_kg.toFixed(1)} kg propellant`);
  return parts.join(' · ');
}

// ---------------------------------------------------------------------------
// Page controls
// ---------------------------------------------------------------------------
const CSS = `
  .replay #fsw, .replay #help, .replay #hc, .replay .nav, .replay #top .live { display: none; }
  .replay #top { max-width: calc(100vw - 40px); flex-wrap: wrap; justify-content: center; white-space: normal;
    width: max-content; row-gap: 4px; }
  .replay-tag { color: var(--warn); font-weight: 600; letter-spacing: 0.08em; }
  #replay { left: 50%; transform: translateX(-50%); bottom: 10px; width: min(720px, calc(100vw - 40px)); }
  #replay .row { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; }
  #replay input { flex: 1; min-width: 120px; accent-color: var(--truth); height: 24px; margin: 0; }
  #replay output { min-width: 11ch; text-align: right; }
  #replay p { margin: 4px 0 0; }
  #replay-run, #replay-credit { color: var(--dim); }
  #replay #replay-credit { font-size: 10px; }
  .replay #cams { bottom: 130px; width: max-content; max-width: calc(100vw - 40px); display: flex; flex-wrap: wrap;
    justify-content: center; }
  #replay-data { display: none; }
  @media (max-width: 760px) {
    #replay { bottom: 6px; padding: 6px; width: calc(100vw - 26px); }
    #replay button, .replay #cams button, #replay-data { min-height: 36px; min-width: 40px; }
    #replay input { order: -1; flex-basis: 100%; height: 32px; }
    #replay output { flex: 1; text-align: left; }
    .replay #cams { bottom: 190px; padding: 4px; gap: 4px; width: calc(100vw - 22px); }
  }
  @media (max-width: 760px), (max-height: 500px) {
    #replay-data { display: inline-block; }
    .replay #truth { display: none; top: 96px; }
    .replay.show-data #truth { display: block; }
  }
  @media (max-height: 500px) {
    #replay-run { display: none; }
    .replay #cams { bottom: 102px; }
    .replay #truth { top: 52px; max-height: calc(100vh - 190px); overflow: auto; z-index: 1; }
  }
`;

function element(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  el.append(...children);
  return el;
}

function buildControls(run) {
  document.head.append(element('style', {}, CSS));
  document.body.classList.add('replay');
  const top = document.getElementById('top');
  // the link pill is about the live sim's lock-step
  document.getElementById('link').parentElement.classList.add('live');
  top.prepend(element('span', { class: 'replay-tag' }, 'SIMULATION REPLAY'));

  const play = element('button', { type: 'button', 'aria-label': 'Play' }, '▶');
  const scrub = element('input', { type: 'range', min: '0', step: '0.1', 'aria-label': 'Sim time' });
  const time = element('output', { 'aria-live': 'off' });
  const speeds = SPEEDS.map(s => element('button', { type: 'button', 'data-speed': s, 'aria-label': `${s} times speed` }, `${s}×`));
  const data = element('button', { type: 'button', id: 'replay-data', 'aria-pressed': 'false' }, 'data');
  const status = element('p', { id: 'replay-status' });
  const bar = element('div', { id: 'replay', class: 'panel', role: 'group', 'aria-label': 'Replay controls' },
    element('div', { class: 'row' }, play, scrub, time, ...speeds, data), status,
    element('p', { id: 'replay-run' }, summaryLine(run)),
    element('p', { id: 'replay-credit' }, 'ISS model and Earth map: NASA. Not affiliated with or endorsed by NASA or SpaceX.'));
  document.body.append(bar);
  data.addEventListener('click', () => {
    data.setAttribute('aria-pressed', String(document.body.classList.toggle('show-data')));
  });
  return { play, scrub, time, speeds, status };
}

// Fetch the recording and drive the viewer from it. view: { phases(map),
// show(message) }. Returns { tick(ms) } for the render loop.
export async function startReplay(url, view) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url}: HTTP ${response.status}`);
  const rec = await response.json();
  if (rec.format !== 'rpod-replay' || !rec.t?.length) throw new Error(`${url} is not a replay recording`);
  view.phases(rec.phases);

  const ui = buildControls(rec.run);
  const clock = new Clock(rec.t[0], rec.t[rec.t.length - 1]);
  // ?t=475 opens paused at that sim time, ?speed=1 sets the speed
  const params = new URLSearchParams(location.search);
  const speed = Number(params.get('speed'));
  if (SPEEDS.includes(speed)) clock.speed = speed;
  if (params.has('t')) clock.seek(Number(params.get('t')) || 0);
  else if (!matchMedia('(prefers-reduced-motion: reduce)').matches) clock.play();
  ui.scrub.min = clock.start;
  ui.scrub.max = clock.end;

  let shown = null, last = null;
  function render() {
    const playing = clock.playing ? '❚❚' : '▶';
    if (ui.play.textContent !== playing) {
      ui.play.textContent = playing;
      ui.play.setAttribute('aria-label', clock.playing ? 'Pause' : 'Play');
    }
    for (const b of ui.speeds) {
      const on = Number(b.dataset.speed) === clock.speed;
      b.classList.toggle('on', on);
      b.setAttribute('aria-pressed', String(on));
    }
    if (clock.t === shown) return;
    shown = clock.t;
    const msg = sampleAt(rec, clock.t);
    view.show(msg);
    ui.scrub.value = clock.t;
    const readout = `${formatTime(clock.t - clock.start)} / ${formatTime(clock.end - clock.start)}`;
    if (ui.time.textContent !== readout) ui.time.textContent = readout;
    ui.scrub.setAttribute('aria-valuetext', readout);
    ui.status.textContent = statusLine(msg, rec.phases);
  }

  ui.play.addEventListener('click', () => { clock.toggle(); render(); });
  ui.scrub.addEventListener('input', () => { clock.seek(Number(ui.scrub.value)); render(); });
  for (const b of ui.speeds) b.addEventListener('click', () => { clock.speed = Number(b.dataset.speed); render(); });
  addEventListener('keydown', (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    // a focused button or slider handles its own keys
    const onControl = e.target instanceof HTMLButtonElement || e.target instanceof HTMLInputElement;
    if (e.code === 'KeyK' || (e.code === 'Space' && !onControl)) clock.toggle();
    else if (!onControl && (e.code === 'ArrowLeft' || e.code === 'ArrowRight')) {
      clock.seek(clock.t + (e.code === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 30 : 5));
    } else return;
    e.preventDefault();
    render();
  });

  render();
  return {
    tick(ms) {
      // clamped, so a tab coming back from the background does not jump ahead
      clock.advance(last === null ? 0 : Math.min(0.25, (ms - last) / 1000));
      last = ms;
      render();
    },
  };
}
