// SPDX-License-Identifier: Apache-2.0
// Line charts: shared by the dashboard panels and the detail window.

import { samples, nowS } from './history.js';
import { setText } from './util.js';

function niceTicks(lo, hi) {
  const raw = (hi - lo) / 3;
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const n = raw / mag;
  const step = (n <= 1 ? 1 : n <= 2 ? 2 : n <= 5 ? 5 : 10) * mag;
  const dec = step >= 1 ? 0 : Math.min(4, Math.ceil(-Math.log10(step)));
  const ticks = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + step * 1e-6; v += step) {
    ticks.push({ v, text: (Math.abs(v) < step * 1e-6 ? 0 : v).toFixed(dec) });
  }
  return ticks;
}

export function makeChartView(cfg, opts = {}) {
  const el = document.createElement('div');
  el.className = 'chart-view';

  const legend = document.createElement('div');
  legend.className = 'chart-legend';
  const single = cfg.series.length === 1;
  const legendVals = cfg.series.map(([, label, slot]) => {
    const item = document.createElement('span');
    item.className = 'lg';
    if (!single) {
      const key = document.createElement('i');
      key.style.background = `var(--s${slot})`;
      item.append(key, label);
    }
    const val = document.createElement('b');
    val.textContent = '---';
    item.appendChild(val);
    legend.appendChild(item);
    return val;
  });
  const at = document.createElement('span');
  at.className = 'at';
  legend.appendChild(at);

  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('class', 'chart-svg');
  el.append(legend, svg);

  const view = { el, win: opts.win || 60, hoverX: null, draw };

  if (opts.interactive) {
    svg.addEventListener('pointermove', e => {
      view.hoverX = e.clientX - svg.getBoundingClientRect().left;
      draw();
    });
    svg.addEventListener('pointerleave', () => { view.hoverX = null; draw(); });
  }

  function draw() {
    const W = svg.clientWidth, H = svg.clientHeight;
    if (!W || !H) return;
    svg.setAttribute('viewBox', `0 0 ${W} ${H}`);

    const now = nowS();
    const earliest = Math.min(...cfg.series.map(([k]) => samples[k]?.[0]?.t ?? now));
    const win = view.win === Infinity ? Math.max(30, now - earliest) : view.win;
    const t0 = now - win;
    const visible = cfg.series.map(([k]) => (samples[k] || []).filter(p => p.t >= t0));
    const all = visible.flat().map(p => p.v);
    if (!all.length) {
      svg.innerHTML = `<text x="${W / 2}" y="${H / 2}" text-anchor="middle">No data yet</text>`;
      return;
    }

    const limits = cfg.limits || [];
    let lo = Math.min(...all, ...limits.map(l => l.v));
    let hi = Math.max(...all, ...limits.map(l => l.v));
    const minSpan = cfg.minSpan ?? 4 * Math.pow(10, -(cfg.dec ?? 2));
    if (hi - lo < minSpan) {
      const mid = (hi + lo) / 2;
      lo = mid - minSpan / 2;
      hi = mid + minSpan / 2;
    }
    const pad = (hi - lo) * 0.08;
    lo -= pad;
    hi += pad;

    const m = { l: 42, r: 8, t: 6, b: 16 };
    const iw = W - m.l - m.r, ih = H - m.t - m.b;
    const x = t => m.l + (t - t0) / win * iw;
    const y = v => m.t + (hi - v) / (hi - lo) * ih;
    const parts = [];

    niceTicks(lo, hi).forEach(tick => {
      const yy = y(tick.v).toFixed(1);
      const cls = Number(tick.text) === 0 ? 'zero' : 'grid';
      parts.push(`<line class="${cls}" x1="${m.l}" x2="${W - m.r}" y1="${yy}" y2="${yy}"/>`,
                 `<text x="${m.l - 5}" y="${(+yy + 3).toFixed(1)}" text-anchor="end">${tick.text}</text>`);
    });
    limits.forEach(l => {
      const yy = y(l.v).toFixed(1);
      parts.push(`<line class="limit" style="stroke:var(--${l.sev})" x1="${m.l}" x2="${W - m.r}" y1="${yy}" y2="${yy}"/>`);
    });
    const axisY = H - 4;
    const ago = s => (s >= 60 ? `-${(s / 60).toFixed(s % 60 ? 1 : 0)} min` : `-${s.toFixed(0)} s`);
    parts.push(`<text x="${m.l}" y="${axisY}">${ago(win)}</text>`,
               `<text x="${m.l + iw / 2}" y="${axisY}" text-anchor="middle">${ago(win / 2)}</text>`,
               `<text x="${W - m.r}" y="${axisY}" text-anchor="end">now</text>`);

    cfg.series.forEach(([, , slot], i) => {
      const pts = visible[i].map(p => `${x(p.t).toFixed(1)},${y(p.v).toFixed(1)}`).join(' ');
      parts.push(`<polyline style="stroke:var(--s${slot})" points="${pts}"/>`);
    });

    // Readout: latest values, or the values under the crosshair.
    let hoverT = null;
    if (view.hoverX !== null) {
      hoverT = t0 + Math.max(0, Math.min(iw, view.hoverX - m.l)) / iw * win;
      parts.push(`<line class="cross" x1="${x(hoverT).toFixed(1)}" x2="${x(hoverT).toFixed(1)}" y1="${m.t}" y2="${H - m.b}"/>`);
    }
    const dec = cfg.dec ?? 2;
    visible.forEach((pts, i) => {
      if (!pts.length) return;
      const p = hoverT === null ? pts[pts.length - 1]
        : pts.reduce((a, b) => Math.abs(b.t - hoverT) < Math.abs(a.t - hoverT) ? b : a);
      setText(legendVals[i], p.v.toFixed(dec) + (cfg.unit ? ' ' + cfg.unit : ''));
    });
    setText(at, hoverT === null ? '' : `${(now - hoverT).toFixed(1)} s ago`);

    svg.innerHTML = parts.join('');
  }
  return view;
}
