// SPDX-License-Identifier: Apache-2.0
// GNC Mission Console: builds the dashboard from layout.js, follows the
// ground console's /events stream and sends commands to /cmd.

import { LC, FLAGS, BAD_FLAGS, LAYOUT, PHASE_SEV, PLAIN } from './layout.js';
import { SPARK_SAMPLES, samples, changes, clock, nowS, pushSample, setSimTime } from './history.js';
import { makeChartView } from './charts.js';
import { initView3d } from './view3d.js';
import { initScenario } from './scenario.js';
import { initThrusters } from './thrusters.js';
import { setText, summarize, fmtDur, fmtSgn, esc } from './util.js';
import { DEFS, LIMITS as L, envelopeLimit, coneAllowedLateral, CLOSING_BAR_MAX } from './defs.js';


const TIPS = {};   // every clickable box, by id

// ---------------------------------------------------------------------------
// Tile construction
// ---------------------------------------------------------------------------
const tiles = {};
const GLYPHS = { green: '●', yellow: '▲', red: '✕' };   // status never by color alone

function makeTile(def) {
  const el = document.createElement('div');
  el.className = 'tile' + (def.hero ? ' hero' : '') + (def.wordy ? ' wordy' : '') + (def.flag ? ' flag' : '');
  el.tabIndex = 0;
  el.dataset.tip = def.id;
  TIPS[def.id] = def;

  const statLabels = def.stats || ['Min', 'Avg', 'Max'];
  el.innerHTML =
    `<div class="tile-head"><span class="tile-label">${esc(def.label)}</span><span class="tile-glyph"></span></div>` +
    `<div class="tile-value"><span class="tile-v">---</span><span class="tile-u">${def.unit || ''}</span></div>` +
    `<div class="tile-sub">${def.sub || ''}</div>` +
    (def.trend ? '<svg class="tile-spark" viewBox="0 0 100 22" preserveAspectRatio="none" aria-hidden="true"><polyline></polyline></svg>' : '') +
    (def.bar !== undefined ? `<div class="tile-bar"><i></i><b style="left:${def.bar}%"></b></div>` : '') +
    (def.strip ? `<div class="tile-strip">${Array.from({ length: def.strip }, (_, i) =>
      `<i title="T${String(i).padStart(2, '0')}">${i}</i>`).join('')}</div>` : '') +
    (def.hero ? `<div class="tile-stats">${statLabels.map(l => `<span><em>${l}</em><b>---</b></span>`).join('')}</div>` : '');

  tiles[def.id] = {
    el, def,
    v: el.querySelector('.tile-v'),
    u: el.querySelector('.tile-u'),
    sub: el.querySelector('.tile-sub'),
    glyph: el.querySelector('.tile-glyph'),
    fill: el.querySelector('.tile-bar i'),
    tick: el.querySelector('.tile-bar b'),
    poly: el.querySelector('polyline'),
    cells: [...el.querySelectorAll('.tile-strip i')],
    stats: [...el.querySelectorAll('.tile-stats b')],
  };
  return el;
}

function makeRow(defs) {
  const row = document.createElement('div');
  row.className = 'row' + (defs[0].hero ? ' hero-row' : '') + (defs[0].flag ? ' flag-row' : '');
  defs.forEach(def => row.appendChild(makeTile(def)));
  return row;
}

const chartViews = [];

function makeChartPanel(def) {
  const el = document.createElement('div');
  el.className = 'tile chart-tile';
  el.tabIndex = 0;
  el.dataset.tip = def.id;
  TIPS[def.id] = def;
  el.innerHTML = `<div class="tile-head"><span class="tile-label">${esc(def.label)} (${esc(def.unit)})</span></div>`;
  const view = makeChartView(def);
  el.appendChild(view.el);
  chartViews.push(view);
  return el;
}

const apRows = {};
LAYOUT.forEach(section => {
  const sec = document.createElement('section');
  sec.className = 'section';
  sec.innerHTML = `<div class="section-title">${esc(section.title)}</div>`;
  section.rows.forEach(defs => sec.appendChild(makeRow(defs)));
  if (section.charts) {
    const row = document.createElement('div');
    row.className = 'row chart-row';
    section.charts.forEach(def => row.appendChild(makeChartPanel(def)));
    sec.appendChild(row);
  }
  if (section.apRow) {
    apRows.parent = sec;
  }
  document.getElementById('tiles').appendChild(sec);
});
initView3d(document.getElementById('tiles'), document.getElementById('v3-toggle'));
const scenario = initScenario();
const thrusters = initThrusters(sendCmd);

function ensureApTiles(fdir) {
  if (apRows.row || !fdir.length) return;
  apRows.row = makeRow(fdir.map(ap => {
    const [cond, response] = ap.label.split(' -> ');
    return {
      id: 'ap' + ap.ap, label: cond, wordy: false,
      tip: ap.monitor
        ? { d: `LC actionpoint ${ap.ap}: ${cond}. Monitor only: it stays PASSIVE and starts no RTS; ` +
               'a failure is an alert for the ground (CS names the table).', src: LC,
            th: 'Green: passing. Red: failing.' }
        : { d: `LC actionpoint ${ap.ap}: ${cond}. On failure the response is ${response}.`, src: LC,
            th: 'Green: active and passing. Red: failing. Yellow: actionpoint not ACTIVE.' },
    };
  }));
  apRows.parent.appendChild(apRows.row);
}

// value text, severity, and optional { sub, pct, tick } (bar fill and tick, % of the bar)
function tile(id, value, sev, opts = {}) {
  const t = tiles[id];
  if (!t) return;
  setText(t.v, value);
  t.el.dataset.sev = sev || '';
  if (t.def.glyph !== false) setText(t.glyph, GLYPHS[sev] || '');
  if (opts.sub !== undefined) setText(t.sub, opts.sub);
  if (opts.pct !== undefined && t.fill) t.fill.style.width = opts.pct + '%';
  if (opts.tick !== undefined && t.tick) t.tick.style.left = opts.tick + '%';
  track(id, value, sev);
}


// ---------------------------------------------------------------------------
// History: numeric values as samples, text states as a list of changes
// ---------------------------------------------------------------------------
const STATE_KEYS = new Set(['range', 'closing', 'lateral', 'corridor', 'pitch', 'yaw', 'roll']);
const DEG = 180 / Math.PI;

function recordState(msg) {
  const t = nowS();
  const [pitch, yaw, roll] = msg.att_err_deg;
  const values = {
    range: msg.range_m, closing: msg.closing_ms, lateral: msg.lateral_m,
    corridor: Math.min(msg.lateral_m / coneAllowedLateral(msg.range_m) * 100, 100), pitch, yaw, roll,
  };
  (msg.ang_vel ?? []).forEach((w, i) => values['w' + 'xyz'[i]] = w * DEG);
  (msg.rel_pos ?? []).forEach((p, i) => values['p' + 'xyz'[i]] = p);
  (msg.rel_vel ?? []).forEach((v, i) => values['v' + 'xyz'[i]] = v);
  for (const key in values) pushSample(key, values[key], t);
}

// Sampling for every other box, driven by what the tile displays.
function track(id, value, sev) {
  if (STATE_KEYS.has(id) || value === '---') return;
  const t = nowS();
  const num = Number(value);
  if (Number.isFinite(num)) {
    if (clock.sim === null) return;     // no time base before the first GNC STATE
    const h = samples[id];
    if (!h || t - h[h.length - 1].t >= 0.19) pushSample(id, num, t);
    return;
  }
  const list = changes[id] ||= [];
  if (!list.length || list[list.length - 1].value !== value) {
    list.push({ t, clock: new Date().toTimeString().slice(0, 8), value, sev });
    if (list.length > 200) list.shift();
  }
}

function renderTrends() {
  for (const t of Object.values(tiles)) {
    if (!t.def.trend) continue;
    const recent = (samples[t.def.id] || []).slice(-SPARK_SAMPLES);
    if (!recent.length) continue;
    const { min, max, avg } = summarize(recent);
    const dec = t.def.dec;
    drawSpark(t.poly, recent, min, max);
    [min, avg, max].forEach((v, i) => setText(t.stats[i], v.toFixed(dec)));
  }
  const phases = changes.phase || [];
  if (phases.length) {
    const s = tiles.phase.stats;
    setText(s[0], fmtDur(nowS() - phases[phases.length - 1].t));
    setText(s[1], phases.length > 1 ? phases[phases.length - 2].value : '---');
    setText(s[2], String(phases.length - 1));
  }
  chartViews.forEach(v => v.draw());
}

function drawSpark(poly, recent, lo, hi) {
  const span = hi - lo;
  const pts = recent.map((p, i) => {
    const x = 100 - (recent.length - 1 - i) / (SPARK_SAMPLES - 1) * 100;
    const y = span < 1e-9 ? 11 : 20 - (p.v - lo) / span * 18;
    return `${x.toFixed(1)},${y.toFixed(1)}`;
  });
  poly.setAttribute('points', pts.join(' '));
}

// ---------------------------------------------------------------------------
// SSE connection
// ---------------------------------------------------------------------------
const MAX_LOG_ENTRIES = 200;
let logCount = 0;
let lastPhase = null;
const phaseHistory = [];

const evtSource = new EventSource('/events');

// HK (1 Hz), STATE (per cycle) and LC HK each carry part of the picture —
// merge them so a packet without a field doesn't blank what another set.
const gncState = {};

evtSource.addEventListener('gnc', e => {
  const msg = JSON.parse(e.data);
  const restarting = gncState.restart?.name;
  Object.assign(gncState, msg);
  if (gncState.restart?.name !== restarting) {
    if (!gncState.restart) newFlight();
    scenario.setRestart(gncState.restart);
  }
  const isState = msg.range_m !== undefined && !!msg.last_rx;
  if (isState) {
    if (setSimTime(msg.sim_time)) simRate.length = 0;
    updateMet(msg);
    recordState(msg);
  }
  if (msg.cmd_history) updateCmdHistory(msg.cmd_history);
  updateGnc(gncState);
  if (isState) renderTrends();
  renderDetail();
  // GNC HK and STATE carry the server's receive time; the snapshot sent on
  // connect may be old, so age it from that rather than from arrival here.
  if (msg.rx_epoch) tlmSeenAt = performance.now() - Math.max(Date.now() / 1000 - msg.rx_epoch, 0) * 1000;
  updateLinkBadge();
});

evtSource.addEventListener('evs', e => {
  const d = JSON.parse(e.data);
  appendLog(d.ts, d.type, d.app, d.msg);
});

evtSource.onopen = () => { sseUp = true; updateLinkBadge(); };
evtSource.onerror = () => { sseUp = false; updateLinkBadge(); };
setInterval(updateLinkBadge, 1000);

// A scenario restart finished: drop what belongs to the flight before it.
// (History and charts clear themselves when sim time goes back.)
function newFlight() {
  lastPhase = null;
  phaseHistory.length = 0;
  document.getElementById('phase-history').innerHTML = '';
  simRate.length = 0;
}

// ---------------------------------------------------------------------------
// GNC update
// ---------------------------------------------------------------------------
// Where an undocking is (GNC HK), under its two buttons
const UNDOCK_STEP = {
  ARMED: 'Armed: UNDOCK opens the hooks',
  RELEASING: 'Hooks opening; ABORT stops it',
  COASTING: 'Released; no thrust yet',
  BACKING: 'Backing away',
  BURN: 'Departure burn',
  DEPARTED: 'Departed, coasting',
};

function updateGnc(d) {
  const phase = d.phase || '---';
  tile('phase', phase, PHASE_SEV[phase] || 'gray');
  setText(document.getElementById('undock-step'), UNDOCK_STEP[d.undock_step] ?? '');
  updateTimeline(phase, d.last_rx);

  updateFdir(d);
  if (d.nav_rps) updateNav(d);
  updateSubsystems(d);
  if (d.last_rx) {          // until the first packet the server's zeros aren't data
    updateFlags(d.flags ?? []);
    updateApproach(d);
    updateLink(d);
  }
}

// Mission elapsed time (sim time) and how fast it is running against the
// wall clock, from the server's receive time of each STATE packet
const simRate = [];     // [rx_epoch, sim_time], the last few seconds
function updateMet(msg) {
  const s = Math.max(msg.sim_time, 0);
  const hh = Math.floor(s / 3600), mm = Math.floor(s / 60) % 60, ss = Math.floor(s % 60);
  setText(document.getElementById('met'), `MET ${hh}:${String(mm).padStart(2, '0')}:${String(ss).padStart(2, '0')}`);
  if (!msg.rx_epoch) return;
  simRate.push([msg.rx_epoch, msg.sim_time]);
  while (simRate.length > 2 && msg.rx_epoch - simRate[0][0] > 5) simRate.shift();
  const dWall = msg.rx_epoch - simRate[0][0];
  if (dWall < 1) return;
  const rate = (msg.sim_time - simRate[0][1]) / dWall;
  setText(document.getElementById('tacc'), rate < 0.05 ? 'PAUSED' : `×${rate.toFixed(rate < 10 ? 1 : 0)}`);
}

// Command history, verified from HK command counters by the server
const CMD_SEV = { SENT: 'gray', ACCEPTED: 'green', REJECTED: 'red', 'NO RESPONSE': 'red',
                  'NO TLM': 'yellow', UNVERIFIED: 'yellow', 'NOT SENT': 'red' };
let lastSentId = null;
function updateCmdHistory(history) {
  document.getElementById('cmd-history').innerHTML = history.slice(-8).reverse().map(c =>
    `<div class="ch-row" title="${esc(c.detail || c.status)}"><span class="ch-time">${esc(c.sent)}</span>` +
    `<span class="ch-name">${esc(c.mnemonic)}</span>` +
    `<span class="ch-status" data-sev="${CMD_SEV[c.status] || ''}">${esc(c.status)}</span></div>`).join('');
  const mine = lastSentId !== null && history.find(c => c.id === lastSentId);
  if (mine) {
    const el = document.getElementById('cmd-result');
    el.textContent = `${mine.mnemonic}: ${mine.status}`;
    el.className = 'cmd-result ' + (mine.status === 'ACCEPTED' ? 'ok' : mine.status === 'SENT' ? '' : 'err');
  }
}

function updateTimeline(phase, rx) {
  if (phase === lastPhase || !rx) return;
  lastPhase = phase;
  phaseHistory.unshift({ rx, phase });
  if (phaseHistory.length > 8) phaseHistory.pop();
  document.getElementById('phase-history').innerHTML = phaseHistory.map(p =>
    `<div class="tl-row"><span class="tl-time">${esc(p.rx)}</span>` +
    `<span class="tl-phase" data-sev="${PHASE_SEV[p.phase] || 'gray'}">${esc(p.phase)}</span></div>`).join('');
}

function updateFlags(flags) {
  FLAGS.forEach(([name]) => {
    const on = flags.includes(name);
    tile('flag_' + name, on ? 'SET' : 'CLEAR', on ? (BAD_FLAGS.has(name) ? 'red' : 'green') : 'gray');
  });
}

function updateApproach(d) {
  const closing = d.closing_ms ?? 0;
  const lateral = d.lateral_m ?? 0;
  const att = d.att_err_deg ?? [0, 0, 0];
  const range = d.range_m ?? 0;

  tile('range', range.toFixed(2), '', {
    sub: closing > 0 ? `Contact in ${fmtDur(range / closing)} at this speed` : 'Not closing',
  });

  // The FSW approach envelope at this range; guidance aims for a fraction of it
  const limit = envelopeLimit(range);
  const guide = limit * L.envelope_guide_frac;
  tiles.closing.def.limits = [{ v: guide, sev: 'yellow' }, { v: limit, sev: 'red' }];
  const closingSev = closing > limit ? 'red' : closing > guide ? 'yellow' : closing > 0 ? 'green' : 'gray';
  tile('closing', fmtSgn(closing, 3), closingSev, {
    pct: Math.min(Math.abs(closing) / CLOSING_BAR_MAX * 100, 100),
    tick: limit / CLOSING_BAR_MAX * 100,
    sub: closing > limit ? `Over the ${limit.toFixed(2)} m/s envelope` : closing > 0 ? `Envelope ${limit.toFixed(2)} m/s here` : 'Not closing',
  });

  const gate = L.lat_entry_m;
  const allowed = coneAllowedLateral(range);
  tile('lateral', lateral.toFixed(3), lateral < gate ? 'green' : lateral <= allowed ? 'yellow' : 'red', {
    pct: Math.min(lateral / 1.0 * 100, 100),
    sub: `APPROACH entry gate ${gate.toFixed(2)} m`,
  });

  const corrPct = Math.min(lateral / allowed * 100, 100);
  tile('corridor', corrPct.toFixed(0), corrPct < 80 ? 'green' : corrPct < 100 ? 'yellow' : 'red',
       { pct: corrPct, sub: `Of ${allowed.toFixed(2)} m cone here` });

  ['pitch', 'yaw', 'roll'].forEach((id, i) => {
    const mag = Math.abs(att[i]);
    tile(id, fmtSgn(att[i], 1), mag < 2 ? 'green' : mag < L.att_revert_deg ? 'yellow' : 'red',
         d.ang_vel ? { sub: `Rate ${fmtSgn(d.ang_vel[i] * DEG, 2)} °/s` } : {});
  });
}

function updateLink(d) {
  const stale = d.stale_sec ?? 0;
  const cmdErr = d.cmd_err ?? 0;
  tile('stale', String(stale), stale >= L.stale_abort_s ? 'red' : stale > 0 ? 'yellow' : 'green',
       { sub: `LC AP0 ABORT at ${L.stale_abort_s} s` });
  tile('lastrx', d.last_rx);
  tile('udp', String(d.sim_state_count ?? '---'));
  tile('cycles', String(d.cycle_count ?? '---'));
  tile('cmdcnt', String(d.cmd_cnt ?? '---'));
  tile('cmderr', String(cmdErr), cmdErr > 0 ? 'red' : 'green');
}

function updateFdir(d) {
  if (d.lc_state && d.lc_state !== '---') tile('lc', d.lc_state, d.lc_state === 'ACTIVE' ? 'green' : 'yellow');

  const fdir = d.fdir ?? [];
  ensureApTiles(fdir);
  fdir.forEach(ap => {
    const response = ap.label.split(' -> ')[1];
    const armed = ap.monitor ? ap.state === 'PASSIVE' : ap.state === 'ACTIVE';
    const sev = !armed ? 'yellow' : ap.result === 'FAIL' ? 'red' : 'green';
    tile('ap' + ap.ap, armed ? ap.result : ap.state, sev,
         { sub: `AP${ap.ap} · ${ap.state} / ${ap.result} · ${response}` });
  });

  if (!d.last_rx) return;
  const streak = d.streak ?? 0;
  tile('streak', String(streak), streak >= L.under_delivery_cycles ? 'red' : streak > 0 ? 'yellow' : 'green');
  if (d.overspeed !== undefined) {
    tile('overspeed', String(d.overspeed), d.overspeed >= L.overspeed_cycles ? 'red' : d.overspeed > 0 ? 'yellow' : 'green');
    tile('corrstreak', String(d.corridor), d.corridor >= L.corridor_cycles ? 'red' : d.corridor > 0 ? 'yellow' : 'green');
    tile('navstreak', String(d.nav_lost), d.nav_lost >= (d.phase === 'APPROACH' ? L.nav_lost_cycles : L.nav_lost_hold_cycles) ? 'red' : d.nav_lost > 0 ? 'yellow' : 'green');
    tile('attstreak', String(d.att_loss), d.att_loss >= L.att_loss_cycles ? 'red' : d.att_loss > 0 ? 'yellow' : 'green');
    tile('drift', d.drift_safe_m > 0 ? d.drift_safe_m.toFixed(1) : '---',
         d.drift_safe_m >= L.passive_safe_range_m ? 'green' : d.drift_safe_m > 0 ? 'yellow' : 'gray');
    const showCam = d.phase === 'DEPART' || d.undock_step === 'BURN' || d.cam_dv > 0;
    tile('cam', showCam ? d.cam_dv.toFixed(3) : '---', d.phase === 'DEPART' ? 'red' : 'gray');
  }
}

// Previous values of counters whose rise, not their size, is the news
const lastCount = {};
function rose(key, value) {
  const up = lastCount[key] !== undefined && value > lastCount[key];
  lastCount[key] = value;
  return up;
}

function updateSubsystems(d) {
  if (d.rcs) {
    const r = d.rcs, fired = new Set(r.fired);
    tiles.rcsfire?.cells.forEach((c, i) => c.classList.toggle('on', fired.has(i)));
    tile('rcsfire', r.fired.length ? `${r.fired.length} of ${tiles.rcsfire.cells.length}` : 'NONE', r.fired.length ? 'cyan' : 'gray');
    tile('rcssat', String(r.saturated_count), rose('rcssat', r.saturated_count) ? 'yellow' : '',
         { sub: `of ${r.request_count} requests` });
    tile('rcsmin', `${r.min_impulse_drops} / ${r.min_impulse_rounds}`);
    tile('rcsres', r.last_residual_norm.toFixed(3));
    tile('rcson', (r.last_max_on_time_s * 1000).toFixed(0));
    thrusters.reported({ outOfUse: r.out_of_use, weak: r.weak, stuckOpen: r.stuck_open, isolated: r.isolated, percent: r.thrust_pct });
    tile('prop', r.prop_used_kg.toFixed(1));
    tile('propwin', r.prop_window_kg.toFixed(1), r.prop_alert ? 'red' : 'green');
  }
  if (d.sim_io) {
    const s = d.sim_io, bad = s.rx_bad_frame + s.rx_bad_crc;
    tile('siorx', String(s.rx_good));
    tile('siobad', String(bad), bad > 0 ? 'yellow' : 'green', { sub: `${s.rx_bad_frame} framing / ${s.rx_bad_crc} CRC` });
    tile('siogap', String(s.rx_seq_gaps), s.rx_seq_gaps > 0 ? 'yellow' : 'green', { sub: `${s.rx_seq_restarts} restarts` });
    tile('siotx', String(s.tx_count), s.tx_errors > 0 ? 'red' : '', { sub: `${s.tx_errors} send errors` });
    tile('siostale', String(s.tx_stale_seq), s.tx_stale_seq > 0 ? 'yellow' : 'green');
  }
  if (d.sc) {
    const c = d.sc;
    const fdirOff = [2, 3, 4].filter(n => c.rts_disabled.includes(n));
    tile('scfdir', fdirOff.length ? `RTS ${fdirOff.join(', ')} DISABLED` : 'ENABLED', fdirOff.length ? 'red' : 'green');
    tile('scrts', c.rts_executing.length ? `RTS ${c.rts_executing.join(', ')}` : 'NONE',
         c.rts_executing.length ? 'yellow' : 'gray', { sub: `${c.rts_started} started` });
    const errs = c.rts_start_errs + c.rts_cmd_errs;
    tile('scerr', `${c.rts_start_errs} / ${c.rts_cmd_errs}`, errs > 0 ? 'red' : 'green');
  }
  if (d.hs) {
    const h = d.hs, hung = Object.entries(h.apps).filter(([, alive]) => !alive).map(([name]) => name);
    if (h.monitors.apps !== 1) tile('hsapps', 'APP MONITOR OFF', 'yellow');   // HS_State_ENABLED = 1
    else tile('hsapps', hung.length ? `HUNG: ${hung.join(', ')}` : `ALL ${Object.keys(h.apps).length} OK`, hung.length ? 'red' : 'green');
    tile('hscpu', h.cpu_avg_pct === null ? '---' : h.cpu_avg_pct.toFixed(1), '',
         { sub: h.cpu_peak_pct === null ? 'not measured here' : `peak ${h.cpu_peak_pct.toFixed(1)} %` });
    tile('hsreset', `${h.resets[0]} / ${h.resets[1]}`, h.resets[0] > 0 ? 'yellow' : 'green');
  }
  if (d.ds) {
    const s = d.ds, errs = s.file_write_errs + s.file_update_errs;
    tile('dsrec', errs ? `${errs} WRITE ERRORS` : s.enabled ? 'RECORDING' : 'DISABLED',
         errs ? 'red' : s.enabled ? 'green' : 'yellow', { sub: `${s.file_writes} writes, ${s.file_updates} file updates` });
    tile('dspkts', String(s.passed), '', { sub: `${s.filtered} filtered, ${s.ignored} ignored` });
  }
  if (d.cs) {
    const c = d.cs;
    tile('cstables', c.tables_err ? `${c.tables_err} MISCOMPARE${c.tables_err > 1 ? 'S' : ''}`
                     : c.enabled ? 'VERIFIED' : `CHECKING ${c.tables_state}`,
         c.tables_err ? 'red' : c.enabled ? 'green' : 'yellow', { sub: `${c.passes} full passes` });
  }
}

function updateNav(d) {
  tile('navrel', d.nav_relnav ? 'VALID' : d.nav_filter ? 'CONVERGING / DEGRADED' : 'NO FIX',
       d.nav_relnav ? 'green' : 'yellow');
  tile('navsensor', d.nav_lidar ? 'LIDAR' : d.nav_cam ? 'DOCKING CAMERA' : d.nav_gps ? 'RELATIVE GPS' : 'NONE',
       d.nav_lidar ? 'green' : 'yellow');
  tile('navatt', !d.nav_att ? 'LOST' : d.nav_st ? (d.nav_pose ? 'STAR TRACKER + LIDAR POSE' : 'STAR TRACKER')
                 : d.nav_pose ? 'LIDAR POSE ONLY' : 'GYRO PROPAGATED',
       !d.nav_att ? 'red' : d.nav_st ? 'green' : 'yellow');
  tile('navlvlh', d.nav_lvlh ? (d.nav_gps ? 'KNOWN + REL-GPS FIX' : 'KNOWN') : 'NO ISS STATE',
       d.nav_lvlh ? 'green' : 'yellow');
  if (d.nav_gyro_bias) {
    tile('sigatt', (d.nav_att_sigma * 180 / Math.PI).toFixed(4), d.nav_att_sigma > L.nav_max_att_sigma_rad ? 'red' : '');
    tile('gbias', d.nav_gyro_bias.map(b => (b * 180 / Math.PI * 3600).toFixed(2)).join(' / '));
    tile('abias', d.nav_accel_bias.map(b => (b / 9.80665 * 1e6).toFixed(1)).join(' / '));
  }
  tile('sigpos', (d.nav_sigma[0] * 100).toFixed(1), d.nav_sigma[0] > L.nav_max_pos_sigma_m ? 'red' : '');
  tile('sigvel', (d.nav_sigma[1] * 1000).toFixed(2), d.nav_sigma[1] > L.nav_max_vel_sigma_ms ? 'red' : '');
  tile('innov', d.nav_innov.toFixed(1), d.nav_innov >= L.nav_gate_sigma ? 'red' : d.nav_innov > 4 ? 'yellow' : '');
  tile('lidarok', String(d.nav_rps[0]));
  tile('lidarrej', String(d.nav_rps[1]), d.nav_rps[1] > 0 ? 'yellow' : '');
  tile('lidarnone', String(d.nav_rps[2]));
  tile('inits', String(d.nav_inits), d.nav_inits > 1 ? 'yellow' : '');
  tile('badread', String(d.nav_sensor_rej), d.nav_sensor_rej > 0 ? 'yellow' : '');
}

// ---------------------------------------------------------------------------
// Event log
// ---------------------------------------------------------------------------
function appendLog(ts, type, app, msg) {
  const log = document.getElementById('event-log');
  const atBottom = log.scrollHeight - log.scrollTop < log.clientHeight + 40;

  const div = document.createElement('div');
  div.className = 'log-entry ' + (LOG_TYPES.includes(type) ? type : '');
  div.innerHTML =
    `<span class="log-ts">${esc(ts || '')}</span>` +
    `<span class="log-type ${esc(type)}">${esc(type)}</span>` +
    `<span class="log-app">${esc(app)}</span>` +
    `<span class="log-msg ${esc(type)}"></span>`;
  div.lastChild.textContent = msg;
  log.appendChild(div);
  logCount++;
  document.getElementById('log-count').textContent = logCount;

  while (log.children.length > MAX_LOG_ENTRIES) log.removeChild(log.firstChild);

  if (atBottom) log.scrollTop = log.scrollHeight;
}

// Event types shown, most severe first; DEBUG (the per-cycle trace) starts hidden
const LOG_TYPES = ['CRIT', 'ERR', 'INF', 'DBG'];
const LOG_SEV = { CRIT: 'red', ERR: 'orange', INF: 'cyan', DBG: 'gray' };
let logShown = new Set(['CRIT', 'ERR', 'INF']);
try {
  const saved = JSON.parse(localStorage.getItem('logShown'));
  if (Array.isArray(saved)) logShown = new Set(saved.filter(t => LOG_TYPES.includes(t)));
} catch {}

function applyLogFilters() {
  const log = document.getElementById('event-log');
  LOG_TYPES.forEach(t => log.classList.toggle('hide-' + t, !logShown.has(t)));
  document.querySelectorAll('#log-filters button').forEach(b => b.setAttribute('aria-pressed', String(logShown.has(b.dataset.type))));
  try { localStorage.setItem('logShown', JSON.stringify([...logShown])); } catch {}
}

LOG_TYPES.forEach(t => {
  const b = document.createElement('button');
  b.textContent = t;
  b.dataset.type = t;
  b.dataset.sev = LOG_SEV[t];
  b.title = `Show ${t} events`;
  b.addEventListener('click', () => {
    if (logShown.has(t)) logShown.delete(t); else logShown.add(t);
    applyLogFilters();
  });
  document.getElementById('log-filters').appendChild(b);
});
applyLogFilters();

function clearLog() {
  document.getElementById('event-log').innerHTML = '';
  logCount = 0;
  document.getElementById('log-count').textContent = '0';
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
function sendCmd(cmd, arg) {
  const el = document.getElementById('cmd-result');
  el.textContent = `Sending ${cmd}…`;
  el.className = 'cmd-result';
  fetch('/cmd', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({cmd, arg})
  })
  .then(r => r.json())
  .then(d => {
    if (d.status === 'OK') {
      lastSentId = d.id;
      el.textContent = `${d.mnemonic}: SENT, awaiting HK`;
      el.className = 'cmd-result';
    } else {
      el.textContent = `${cmd}: ${d.status}`;
      el.className = 'cmd-result err';
    }
  })
  .catch(e => {
    el.textContent = `${cmd}: ${e}`;
    el.className = 'cmd-result err';
  });
}

// Command rail and keyboard map, both from the dictionary
const TONE_CLASS = { go: 'safe', danger: 'danger' };
const KEYMAP = {};
DEFS.commands.forEach(c => {
  if (c.key) KEYMAP[c.key] = c.mnemonic;
  const group = c.group && document.querySelector(`.rail [data-group="${c.group}"]`);
  if (!group) return;
  const b = document.createElement('button');
  b.className = 'cmd-btn ' + (TONE_CLASS[c.tone] || '');
  b.dataset.cmd = c.mnemonic;
  b.title = `${c.mnemonic}: ${c.description} (${c.hazard})`;
  b.append(c.label + ' ');
  const kbd = document.createElement('span');
  kbd.className = 'kbd';
  kbd.textContent = c.key.toUpperCase();
  b.appendChild(kbd);
  b.addEventListener('click', () => sendCmd(c.mnemonic));
  group.appendChild(b);
});
document.getElementById('log-clear-btn').addEventListener('click', clearLog);
document.getElementById('log-mode-btn').addEventListener('click', cycleLogMode);

// Keyboard shortcuts. The framed 3D view hands its letter keys here too, until
// its hand controllers are taken (ground/viewer/keys.js).
function onShortcut(e) {
  if (e.key === 'Escape') { if (!detail) deselect(); return; }
  if ((e.key === 'Enter' || e.key === ' ') && e.target.matches('.tile[data-tip]')) {
    e.preventDefault();
    activateBox(e.target);
    return;
  }
  if (e.target.tagName === 'INPUT') return;
  // Leave browser shortcuts alone: Cmd+A must not ABORT, Cmd+R must not RESET.
  if (e.metaKey || e.ctrlKey || e.altKey) return;
  // one press, one command: a held key's auto-repeat sends nothing more
  if (e.repeat) return;
  const mnemonic = KEYMAP[e.key.toLowerCase()];
  if (mnemonic) sendCmd(mnemonic);
}
document.addEventListener('keydown', onShortcut);
window.consoleShortcut = onShortcut;

// ---------------------------------------------------------------------------
// Box selection: first click highlights and shows the tooltip, second expands
// ---------------------------------------------------------------------------
const tipEl = document.getElementById('tip');
let selected = null;

function activateBox(box) {
  if (box === selected) openDetail(box); else selectBox(box);
}

function selectBox(box) {
  deselect();
  selected = box;
  box.classList.add('selected');
  const entry = TIPS[box.dataset.tip];
  tipEl.innerHTML = `<div class="tip-title">${esc(entry.label)}</div>` +
    (PLAIN[entry.id] ? `<div class="tip-plain">${esc(PLAIN[entry.id])}</div>` : '') +
    `<div class="tip-body">${esc(entry.tip.d)}</div>` +
    (entry.trend ? '<div class="tip-meta">Trend and Min/Avg/Max cover the last 30 s.</div>' : '') +
    (entry.tip.th ? `<div class="tip-meta">${esc(entry.tip.th)}</div>` : '') +
    `<div class="tip-meta">${esc(entry.tip.src)}</div>` +
    '<div class="tip-hint">Click again to expand</div>';
  tipEl.hidden = false;
  positionTip();
}

function deselect() {
  if (selected) selected.classList.remove('selected');
  selected = null;
  tipEl.hidden = true;
}

function positionTip() {
  if (!selected) return;
  const r = selected.getBoundingClientRect();
  const t = tipEl.getBoundingClientRect();
  const left = Math.max(6, Math.min(r.left, innerWidth - t.width - 6));
  const top = r.top - t.height - 6 >= 6 ? r.top - t.height - 6 : r.bottom + 6;
  tipEl.style.left = left + 'px';
  tipEl.style.top = top + 'px';
}

document.addEventListener('click', e => {
  if (detail) return;
  const box = e.target.closest('.tile[data-tip]');
  if (box) activateBox(box); else deselect();
});
document.getElementById('tiles').addEventListener('scroll', positionTip);
window.addEventListener('scroll', positionTip);
window.addEventListener('resize', positionTip);

// ---------------------------------------------------------------------------
// Detail window
// ---------------------------------------------------------------------------
const dlg = document.getElementById('detail');
const $ = id => document.getElementById(id);
let detail = null;    // { entry, view } while the window is open

function openDetail(box) {
  const entry = TIPS[box.dataset.tip];
  deselect();

  // A chart panel brings its series; a numeric box charts its own samples;
  // a text box (phase, flags, actionpoints) lists its changes instead.
  const isNumeric = !!samples[entry.id]?.length;
  const cfg = entry.series ? entry
    : isNumeric ? { series: [[entry.id, entry.label, 1]], unit: entry.unit || '', dec: entry.dec ?? numericDec(entry.id),
                    get limits() { return entry.limits; }, minSpan: entry.minSpan }
    : null;
  detail = { entry, view: cfg ? makeChartView(cfg, { interactive: true, win: 60 }) : null };

  $('detail-title').textContent = entry.series ? `${entry.label} (${entry.unit})` : entry.label;
  $('detail-plain').textContent = PLAIN[entry.id] || entry.tip.d;
  $('detail-desc').textContent = entry.tip.d;
  $('detail-colors').hidden = !entry.tip.th;
  $('detail-th').textContent = entry.tip.th || '';
  $('detail-src').textContent = entry.tip.src;
  $('detail-now').hidden = !!entry.series;
  $('detail-ranges').hidden = !cfg;
  $('detail-chart').replaceChildren(...(cfg ? [detail.view.el] : []));
  $('detail-thead').innerHTML = '<tr>' + (cfg
    ? ['Series', 'Current', 'Min', 'Max', 'Avg', 'Samples']
    : ['Time', 'Value', 'Held']).map(h => `<th>${h}</th>`).join('') + '</tr>';
  setRange(60);

  dlg.showModal();
  renderDetail();
}

// How many decimals the tile itself shows, so the stats table matches it.
function numericDec(id) {
  const text = tiles[id]?.v.textContent ?? '';
  return (text.split('.')[1] || '').length;
}

function setRange(win) {
  if (detail.view) detail.view.win = win;
  document.querySelectorAll('#detail-ranges button').forEach(b => {
    const w = b.dataset.win === 'all' ? Infinity : Number(b.dataset.win);
    b.setAttribute('aria-pressed', String(w === win));
  });
}

function renderDetail() {
  if (!detail) return;
  const { entry, view } = detail;

  const t = tiles[entry.id];
  if (t) {
    setText($('detail-v'), t.v.textContent);
    setText($('detail-u'), t.u.textContent);
    setText($('detail-sub'), t.sub.textContent);
    $('detail-now').dataset.sev = t.el.dataset.sev || '';
  }

  if (view) {
    view.draw();
    renderStatsTable(view);
  } else {
    renderChangesTable(entry.id);
  }
}

function renderStatsTable(view) {
  const now = nowS();
  const cfg = detail.entry.series ? detail.entry : { series: [[detail.entry.id, detail.entry.label, 1]],
                                                     dec: detail.entry.dec ?? numericDec(detail.entry.id) };
  const t0 = view.win === Infinity ? -Infinity : now - view.win;
  $('detail-tbody').innerHTML = cfg.series.map(([key, label]) => {
    const pts = (samples[key] || []).filter(p => p.t >= t0);
    if (!pts.length) return `<tr><td>${esc(label)}</td><td>---</td><td>---</td><td>---</td><td>---</td><td>0</td></tr>`;
    const { min, max, avg } = summarize(pts);
    const cells = [pts[pts.length - 1].v, min, max, avg].map(v => v.toFixed(cfg.dec ?? 2));
    return `<tr><td>${esc(label)}</td>${cells.map(c => `<td>${c}</td>`).join('')}<td>${pts.length}</td></tr>`;
  }).join('');
}

function renderChangesTable(id) {
  const list = changes[id] || [];
  if (!list.length) {
    $('detail-tbody').innerHTML = '<tr><td colspan="3">No data received yet.</td></tr>';
    return;
  }
  const now = nowS();
  $('detail-tbody').innerHTML = list.map((c, i) => {
    const held = (i + 1 < list.length ? list[i + 1].t : now) - c.t;
    return `<tr><td>${esc(c.clock)}</td><td data-sev="${c.sev || ''}">${esc(c.value)}</td>` +
           `<td>${i + 1 < list.length ? fmtDur(held) : fmtDur(held) + ' (now)'}</td></tr>`;
  }).reverse().join('');
}

document.getElementById('detail-ranges').addEventListener('click', e => {
  const b = e.target.closest('button');
  if (!b) return;
  setRange(b.dataset.win === 'all' ? Infinity : Number(b.dataset.win));
  renderDetail();
});
dlg.querySelector('.detail-close').addEventListener('click', () => dlg.close());
dlg.addEventListener('click', e => { if (e.target === dlg) dlg.close(); });   // backdrop
dlg.addEventListener('close', () => { detail = null; });

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
// LIVE while GNC telemetry is under TLM_STALE_S old. Otherwise the badge says
// why, and the tiles dim: what they show is the last value received.
const TLM_STALE_S = 3;
let sseUp = false;
let tlmSeenAt = null;      // performance.now() of the newest GNC HK/STATE packet

function updateLinkBadge() {
  const age = tlmSeenAt === null ? null : (performance.now() - tlmSeenAt) / 1000;
  let text, cls;
  if (!sseUp)                 [text, cls] = ['○ NO SERVER', 'bad'];
  else if (gncState.restart)  [text, cls] = ['◌ RESTARTING', 'wait'];
  else if (age === null)      [text, cls] = ['○ NO TLM', 'wait'];
  else if (age > TLM_STALE_S) [text, cls] = [`◐ STALE ${fmtDur(age)}`, 'wait'];
  else                        [text, cls] = ['● LIVE', 'live'];
  const el = document.getElementById('conn-badge');
  setText(el, text);
  el.className = cls;
  document.body.classList.toggle('stale', !!gncState.restart || (cls !== 'live' && age !== null));
}

// ---------------------------------------------------------------------------
// Event log view: collapsed -> semi (no messages) -> full
// ---------------------------------------------------------------------------
const LOG_MODES = {
  collapsed: { next: 'semi',      glyph: '‹', hint: 'Show time, severity and app' },
  semi:      { next: 'full',      glyph: '‹', hint: 'Show full messages' },
  full:      { next: 'collapsed', glyph: '»', hint: 'Collapse the log' },
};
let logMode = 'full';

function setLogMode(mode) {
  const log = document.getElementById('event-log');
  const atBottom = log.scrollHeight - log.scrollTop < log.clientHeight + 40;

  logMode = mode;
  document.querySelector('.content').dataset.log = mode;
  const btn = document.getElementById('log-mode-btn');
  btn.textContent = LOG_MODES[mode].glyph;
  btn.title = LOG_MODES[mode].hint;
  btn.setAttribute('aria-label', LOG_MODES[mode].hint);

  if (atBottom) log.scrollTop = log.scrollHeight;
  chartViews.forEach(v => v.draw());    // the boxes just changed width
  positionTip();
  try { localStorage.setItem('logMode', mode); } catch {}
}

function cycleLogMode() {
  setLogMode(LOG_MODES[logMode].next);
}

let savedLogMode = null;
try { savedLogMode = localStorage.getItem('logMode'); } catch {}
setLogMode(LOG_MODES[savedLogMode] ? savedLogMode : 'full');

// Clock
function tickClock() {
  document.getElementById('clock').textContent =
    new Date().toISOString().slice(11, 19) + ' UTC';
}
tickClock();
setInterval(tickClock, 1000);
