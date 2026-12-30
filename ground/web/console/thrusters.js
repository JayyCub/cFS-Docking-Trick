// SPDX-License-Identifier: Apache-2.0
// Failing thrusters in flight: a panel that sets each Draco's health in the
// simulation (POST /viewer/thrusters). Flight software is not told. Locked on
// every page load against accidents. What it shows is what the simulation
// reports (GET /viewer/state), never what was last asked for. It polls rather
// than opening another event stream, because a browser allows only six
// connections to one server. The functions above "Page" have no DOM in them
// (tests/viewer/console_ui.test.mjs).

export const GROUPS = [
  { title: 'Approach', note: 'push Dragon forward', ids: [4, 5, 6, 7] },
  { title: 'Brake, yaw', note: 'push back and turn left or right', ids: [8, 9, 10, 11] },
  { title: 'Brake, pitch', note: 'push back and turn up or down', ids: [12, 13, 14, 15] },
  { title: 'Deorbit', note: 'not used in this flight', ids: [0, 1, 2, 3] },
];
export const settable = (i) => i >= 4;
export const thrName = (i) => `T${String(i).padStart(2, '0')}`;

// Why nothing can be set, or "" if it can. state: the last /viewer/state, or null.
export function unavailable(state) {
  if (!state?.connected) return 'The simulation is not connected.';
  if (!Array.isArray(state.rcs_health) || state.rcs_health.includes(null)) {
    return 'This simulation does not report thruster health. Rebuild it with sim/build.sh.';
  }
  return '';
}

// { percent, state, text } for one thruster, as the simulation reports it.
export function describe(sim, i) {
  if (!settable(i)) return { percent: null, state: 'off', text: 'disabled' };
  const percent = Math.round(sim.rcs_health[i] * 1000) / 10;
  if (sim.rcs_enabled?.[i] === 0) return { percent, state: 'scenario', text: 'failed by scenario' };
  if (percent <= 0) return { percent, state: 'dead', text: '0 %, dead' };
  if (percent < 100) return { percent, state: 'weak', text: `${percent} %, weak` };
  return { percent, state: 'ok', text: '100 %, healthy' };
}

// The line beside the button, "" with every thruster healthy.
export function degradedText(state) {
  if (unavailable(state)) return '';
  const bad = [];
  for (let i = 4; i < 16; i++) {
    const d = describe(state, i);
    if (d.state !== 'ok') bad.push(`${thrName(i)} ${d.state === 'weak' ? `${d.percent} %` : d.state === 'dead' ? 'dead' : 'failed by scenario'}`);
  }
  if (!bad.length) return '';
  return `${bad.length} thruster${bad.length > 1 ? 's' : ''} degraded: ${bad.join(', ')}`;
}

// What flight software worked out by itself, "" if nothing.
export function foundText(weak, percent, stuckOpen = []) {
  const found = [];
  if (stuckOpen.length) found.push(`stuck open: ${stuckOpen.map(thrName).join(', ')}`);
  if (weak.length) found.push(`weak: ${weak.map((i) => `${thrName(i)} (${percent[i]} %)`).join(', ')}`);
  return found.length ? `Flight software found ${found.join('; ')}` : '';
}

export const setBody = (i, percent) => JSON.stringify({ thruster: i, percent });
export const RESTORE_BODY = JSON.stringify({ restore: true });

// ---------------------------------------------------------------------------
// Page
// ---------------------------------------------------------------------------
const POLL_MS = 1000;
const LOCKED = 'Locked. Unlock to make thrusters weak or dead.';
const ARMED = 'FAILURES ARMED: changes act on the flying vehicle at once. Flight software is not told.';

// sendCmd(mnemonic, argument) sends a command to flight software. Returns
// { reported({ outOfUse, weak, stuckOpen, isolated, percent }) }: what flight software reports, from its
// telemetry: the thrusters out of use, the ones it has found weak, the isolation valves closed, and the thrust
// it estimates each one delivers. Those buttons are commands, not failures, so the lock does not
// hold them back; flight software refuses to give up control.
export function initThrusters(sendCmd = () => {}) {
  const $ = (id) => document.getElementById(id);
  const panel = $('thr-panel'), open = $('thr-open'), lock = $('thr-lock'), restore = $('thr-restore');
  const rows = {};
  let out = null, isolated = null, weak = [], stuckOpen = [], percent = [];     // out: unknown until RCS telemetry arrives
  let sim = null, unlocked = false, polling = false;
  const dragging = new Set();      // sliders being moved: the reports must not pull them back

  for (const g of GROUPS) {
    const box = document.createElement('fieldset');
    box.append(Object.assign(document.createElement('legend'), { textContent: `${g.title}: ${g.note}` }));
    for (const i of g.ids) {
      const row = Object.assign(document.createElement('div'), { className: 'thr-row' });
      const name = Object.assign(document.createElement('b'), { textContent: thrName(i) });
      const text = Object.assign(document.createElement('span'), { className: 'thr-state' });
      row.append(name);
      if (settable(i)) {
        const slider = Object.assign(document.createElement('input'), { type: 'range', min: 0, max: 100, step: 5, value: 100 });
        slider.setAttribute('aria-label', `${thrName(i)} thrust, percent`);
        slider.addEventListener('input', () => { dragging.add(i); text.textContent = `set ${slider.value} %`; });
        slider.addEventListener('change', () => send(setBody(i, Number(slider.value)), i));
        const kill = Object.assign(document.createElement('button'), { type: 'button', className: 'cmd-btn danger', textContent: 'Kill' });
        kill.setAttribute('aria-label', `Kill ${thrName(i)}`);
        kill.addEventListener('click', () => send(setBody(i, 0), i));
        const use = Object.assign(document.createElement('button'), { type: 'button', className: 'cmd-btn' });
        use.addEventListener('click', () => sendCmd(out?.includes(i) ? 'RCS_THRUSTER_IN' : 'RCS_THRUSTER_OUT', i));
        const valve = Object.assign(document.createElement('button'), { type: 'button', className: 'cmd-btn' });
        valve.addEventListener('click', () => sendCmd(isolated?.includes(i) ? 'RCS_DEISOLATE' : 'RCS_ISOLATE', i));
        row.append(slider, text, kill, use, valve);
        rows[i] = { row, text, slider, kill, use, valve };
      } else {
        row.append(text);
        rows[i] = { row, text };
      }
      box.append(row);
    }
    $('thr-groups').append(box);
  }

  function render() {
    const why = unavailable(sim), can = unlocked && !why;
    const degraded = [degradedText(sim), foundText(weak, percent, stuckOpen), out?.length ? `Out of use: ${out.map(thrName).join(', ')}` : '',
      isolated?.length ? `Isolation valve closed: ${isolated.map(thrName).join(', ')}` : ''].filter(Boolean).join('. ');
    if ($('thr-degraded').textContent !== degraded) $('thr-degraded').textContent = degraded;
    lock.textContent = unlocked ? 'Lock' : 'Unlock';
    lock.setAttribute('aria-pressed', String(unlocked));
    panel.classList.toggle('armed', unlocked);
    const note = why || (unlocked ? ARMED : LOCKED);
    if ($('thr-note').textContent !== note) $('thr-note').textContent = note;
    restore.disabled = !can;
    for (const [key, r] of Object.entries(rows)) {
      const i = Number(key), d = why && settable(i) ? { percent: null, state: 'off', text: 'unknown' } : describe(sim, i);
      r.row.dataset.state = d.state;
      if (r.use) {
        const label = out?.includes(i) ? 'Use again' : 'Stop using';
        r.use.disabled = out === null;
        if (r.use.textContent !== label) {
          r.use.textContent = label;
          r.use.setAttribute('aria-label', `${label} ${thrName(i)} (flight software)`);
        }
        r.row.dataset.use = out?.includes(i) || isolated?.includes(i) ? 'out' : 'in';
        const move = isolated?.includes(i) ? 'Open valve' : 'Close valve';
        r.valve.disabled = isolated === null;
        if (r.valve.textContent !== move) {
          r.valve.textContent = move;
          r.valve.setAttribute('aria-label', `${move} upstream of ${thrName(i)} (flight software)`);
        }
      }
      r.row.dataset.found = stuckOpen.includes(i) || weak.includes(i) ? 'weak' : '';
      if (r.slider) {
        r.slider.disabled = r.kill.disabled = !can;
        if (dragging.has(i) && can) continue;
        if (d.percent !== null) r.slider.value = d.percent;
        r.slider.setAttribute('aria-valuetext', d.text);
      }
      if (r.text.textContent !== d.text) r.text.textContent = d.text;
    }
  }

  async function poll() {
    if (polling) return;
    polling = true;
    try {
      const res = await fetch('/viewer/state', { cache: 'no-store' });
      sim = res.ok ? await res.json() : null;
    } catch {
      sim = null;
    }
    polling = false;
    render();
  }

  async function send(body, i = null) {
    let status;
    try {
      const res = await fetch('/viewer/thrusters', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body,
      });
      status = (await res.json()).status;
    } catch (e) {
      status = `ERROR: ${e}`;
    }
    $('thr-result').textContent = status === 'OK' ? '' : status;
    // the simulation reports 20 times a second: by now it has the new value
    setTimeout(() => {
      if (i === null) dragging.clear();
      else dragging.delete(i);
      poll();
    }, 200);
  }

  open.addEventListener('click', () => {
    panel.hidden = !panel.hidden;
    open.setAttribute('aria-expanded', String(!panel.hidden));
    render();
  });
  lock.addEventListener('click', () => {
    unlocked = !unlocked;
    dragging.clear();
    render();
  });
  restore.addEventListener('click', () => send(RESTORE_BODY));

  render();
  poll();
  setInterval(poll, POLL_MS);
  return { reported(r) { out = r.outOfUse; isolated = r.isolated || []; weak = r.weak; stuckOpen = r.stuckOpen || []; percent = r.percent; render(); } };
}
