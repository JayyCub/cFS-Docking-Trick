// SPDX-License-Identifier: Apache-2.0
// Monte Carlo dashboard: polls tools/mc_dashboard.py and draws what it says.
// Log text goes in as text nodes only, never as HTML.

const POLL_MS = 3000;
const $ = (id) => document.getElementById(id);
const SVG = "http://www.w3.org/2000/svg";

let data = null;       // the last state received
let chosen = "";       // run picked by hand; "" follows the newest
let openSeed = null;   // seed shown in the dialog
let lastOk = 0;
let timer = 0;
let request = 0;       // answers to an older request are dropped

function el(tag, props = {}, ...kids) {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...kids);
  return e;
}

function svg(tag, attrs, text) {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (text !== undefined) e.textContent = text;
  return e;
}

const known = (v) => typeof v === "number";
const num = (v, dec) => (known(v) ? v.toFixed(dec) : "–");
const clock = (s) => new Date(s * 1000).toLocaleTimeString([], { hour: "numeric", minute: "2-digit" });

function span(s) {
  if (s < 60) return `${Math.round(s)} s`;
  if (s < 600) return `${Math.floor(Math.round(s) / 60)} min ${Math.round(s) % 60} s`;
  const m = Math.round(s / 60);
  return m < 60 ? `${m} min` : `${Math.floor(m / 60)} h ${m % 60} min`;
}

function runLabel(name) {
  const m = /^mc_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)/.exec(name);
  if (!m) return name;
  const d = new Date(+m[1], m[2] - 1, +m[3], +m[4], +m[5]);
  return d.toLocaleString([], { month: "short", day: "numeric", hour: "numeric", minute: "2-digit" });
}

// Progress

function drawProgress(d) {
  const names = { running: "Running", building: "Building", finished: "Finished", stopped: "Stopped early" };
  if ($("state").textContent !== names[d.state]) $("state").textContent = names[d.state];
  $("state").dataset.s = d.state;
  const o = d.outcomes;
  $("done").textContent = d.total ? `${o.cases} / ${d.total}` : o.cases;
  $("done-of").textContent = "seeds done";
  $("docked").textContent = o.cases ? `${o.docked} / ${o.cases}` : "–";
  $("docked-note").textContent = o.interval
    ? `docked; true rate likely ${Math.floor(o.interval[0] * 100)}–${Math.ceil(o.interval[1] * 100)}%` : "docked";
  if (d.state === "running" && known(d.remaining_s)) {
    $("eta").textContent = span(d.remaining_s);
    $("eta-note").textContent = `left, done about ${clock(d.now + d.remaining_s)}`;
  } else if (d.state === "running" || d.state === "building") {
    $("eta").textContent = "–";
    $("eta-note").textContent = d.state === "building" ? "waiting for the build" : "estimate after the first seed";
  } else {
    $("eta").textContent = d.started && d.ended ? span(d.ended - d.started) : "–";
    $("eta-note").textContent = "total time";
  }
  $("fill").style.width = `${d.total ? Math.min(100, 100 * o.cases / d.total) : 0}%`;

  const bad = [];
  if (o.cases > o.docked) bad.push(`${o.cases - o.docked} did not dock`);
  if (o.aborted) bad.push(`${o.aborted} aborted`);
  if (o.errors) bad.push(`${o.errors} with link, sim or summary errors`);
  const out = d.rows.filter((r) => r.outside.length).length;
  if (out) bad.push(`${out} outside a limit`);
  let text = bad.length ? `${bad.join(", ")}.` : o.cases ? "No problems." : "";
  if (d.typical_s) text += ` A seed typically takes ${span(d.typical_s)}.`;
  if (d.state === "stopped") {
    text += o.cases ? " The run ended before every seed was flown."
      : ` The run ended before the first result. See the logs in run_logs/${d.run}/.`;
  }
  $("problems").textContent = text.trim();
}

function drawCurrent(d) {
  $("now").hidden = !d.current;
  if (!d.current) return;
  const { seed, elapsed, events } = d.current;
  $("now-title").textContent = `Flying seed ${seed}${known(elapsed) ? `, ${span(elapsed)} so far` : ""}`;
  const latest = events.slice(-5).reverse();
  $("now-events").replaceChildren(...(latest.length ? latest : ["Starting up"]).map((t) => el("li", { textContent: t })));
}

function drawSeeds(d) {
  const rows = new Map(d.rows.map((r) => [r.seed, r]));
  const button = (s) => {
    const r = rows.get(s);
    const live = d.current && d.current.seed === s;
    const [mark, cls, word] = r ? (r.good ? ["✓", "good", "docked"] : ["✕", "bad", "problem"])
      : live ? ["▸", "live", "flying"] : ["·", "", "waiting"];
    const b = el("button", { type: "button", disabled: !r && !live, onclick: () => openCase(s) },
      el("i", { className: cls, textContent: mark }), String(s));
    b.dataset.seed = s;
    b.setAttribute("aria-label", `Seed ${s}, ${word}`);
    return b;
  };
  for (const [id, seeds] of [["seeds", d.seeds], ["bad", d.rows.filter((r) => !r.good).map((r) => r.seed)]]) {
    const box = $(id);
    const focus = box.contains(document.activeElement) ? document.activeElement.dataset.seed : null;
    box.replaceChildren(...seeds.map(button));
    if (focus) box.querySelector(`[data-seed="${focus}"]`)?.focus();
  }
}

// Charts

function ticks(lo, hi) {
  const raw = (hi - lo) / 3;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((k) => k * mag).find((k) => k >= raw);
  const out = [];
  for (let i = Math.ceil(lo / step - 1e-9); i * step <= hi + step * 1e-9; i++) out.push(i * step);
  const text = (v) => Number(v.toPrecision(6)).toString();
  return out.map((v) => [v, text(v)]);
}

function drawChart(c, seeds) {
  const box = el("div", { className: "chart" }, el("h3", { textContent: `${c.title} (${c.unit})` }));
  if (!c.points.length) {
    box.append(el("p", { className: "note", textContent: "No values recorded." }));
    return box;
  }
  let stats = `Mean ${num(c.mean, c.dec)}`;
  if (known(c.sd)) stats += ` ± ${num(c.sd, c.dec)}`;
  stats += `, range ${num(c.min, c.dec)} to ${num(c.max, c.dec)}`;
  if (known(c.base_mean)) stats += `. Baseline ${num(c.base_mean, c.dec)} ± ${num(c.base_sd, c.dec)}`;
  box.append(el("p", { className: "note", textContent: stats }));

  const W = Math.max(260, chartWidth()), H = 170, L = 44, R = 10, T = 16, B = 22;
  // Always show the limits, so a dot's distance from one is its margin
  const all = [c.min, c.max, c.lo, c.hi].filter(known);
  let lo = known(c.hi) && !known(c.lo) ? 0 : Math.min(...all), hi = Math.max(...all);
  const pad = (hi - lo || Math.abs(hi) || 1) * 0.08;
  if (lo !== 0) lo -= pad;
  hi += pad;
  const s0 = Math.min(...seeds), s1 = Math.max(...seeds);
  const x = (s) => (s1 === s0 ? (L + W - R) / 2 : L + 8 + (s - s0) / (s1 - s0) * (W - L - R - 16));
  const y = (v) => T + (hi - v) / (hi - lo) * (H - T - B);

  const g = svg("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": `${c.title}. ${stats}.` });
  for (const [v, text] of ticks(lo, hi)) {
    g.append(svg("line", { class: "grid", x1: L, x2: W - R, y1: y(v), y2: y(v) }));
    g.append(svg("text", { x: L - 6, y: y(v) + 4, "text-anchor": "end" }, text));
  }
  for (const v of [c.lo, c.hi].filter(known)) {
    g.append(svg("line", { class: "limit", x1: L, x2: W - R, y1: y(v), y2: y(v) }));
    g.append(svg("text", { x: W - R, y: y(v) - 4, "text-anchor": "end" }, `Limit ${v}`));
  }
  g.append(svg("text", { x: x(s0), y: H - 5, "text-anchor": "middle" }, s0));
  if (s1 !== s0) g.append(svg("text", { x: x(s1), y: H - 5, "text-anchor": "middle" }, s1));
  g.append(svg("text", { x: (L + W - R) / 2, y: H - 5, "text-anchor": "middle" }, "Seed"));

  const dense = seeds.length > 60;
  if (dense) g.classList.add("dense");
  const dots = c.points.map(([seed, v]) => {
    const out = (known(c.lo) && v < c.lo) || (known(c.hi) && v > c.hi);
    const dot = svg("circle", { class: out ? "dot out" : "dot", cx: x(seed), cy: y(v), r: dense ? 3 : 5 });
    g.append(dot);
    return { seed, v, out, dot, px: x(seed), py: y(v) };
  });
  const nearest = (ev) => {
    const r = g.getBoundingClientRect();
    const mx = (ev.clientX - r.left) * W / r.width, my = (ev.clientY - r.top) * H / r.height;
    const far = (p) => Math.hypot(p.px - mx, p.py - my);
    const p = dots.reduce((a, b) => (far(b) < far(a) ? b : a));
    return far(p) < 30 ? p : null;
  };
  const clear = () => { $("tip").hidden = true; g.querySelector(".on")?.classList.remove("on"); };
  g.addEventListener("pointermove", (ev) => {
    if (ev.pointerType === "touch") return;   // a tap opens the seed instead
    clear();
    const p = nearest(ev);
    if (!p) return;
    p.dot.classList.add("on");
    const tip = $("tip");
    tip.textContent = `Seed ${p.seed}: ${num(p.v, c.dec)} ${c.unit}${p.out ? ", outside the limit" : ""}`;
    tip.hidden = false;
    tip.style.left = `${Math.max(8, Math.min(ev.clientX + 12, innerWidth - tip.offsetWidth - 8))}px`;
    tip.style.top = `${Math.max(8, ev.clientY - tip.offsetHeight - 10)}px`;
  });
  g.addEventListener("pointerleave", clear);
  g.addEventListener("click", (ev) => { const p = nearest(ev); if (p) { clear(); openCase(p.seed); } });
  box.append(g);
  return box;
}

function chartWidth() {
  const box = $("charts"), gap = 16;
  const cols = Math.max(1, Math.floor((box.clientWidth + gap) / (320 + gap)));
  return (box.clientWidth - gap * (cols - 1)) / cols - 24;
}

function drawCharts(d) {
  $("tip").hidden = true;
  $("charts").replaceChildren(...d.charts.map((c) => drawChart(c, d.seeds)));
}

// Verdicts and table

function item(ok, title, detail) {
  const [mark, cls] = ok === null ? ["?", ""] : ok ? ["✓", "good"] : ["✕", "bad"];
  const body = el("div", {}, title);
  if (detail) body.append(el("small", { textContent: detail }));
  return el("li", {}, el("span", { className: cls, textContent: mark }), body);
}

function drawVerdicts(d) {
  const b = d.baseline, soFar = d.state === "finished" ? "" : " so far";
  $("base").textContent = {
    none: "The baseline file could not be read.",
    early: d.state === "finished" || d.state === "stopped"
      ? `Not compared: it takes at least ${b.min} seeds that are also in ${b.name}.`
      : `Compared once ${b.min} seeds that are also in ${b.name} are done. Fewer give too many false warnings.`,
    matches: `Matches ${b.name}${soFar}: means within 1 standard deviation, spread within 2×.`,
    differs: `Differs from ${b.name}${soFar}:`,
  }[b.state];
  $("base-fails").replaceChildren(...(b.fails || []).map((f) => item(false, f)));
  $("reqs").replaceChildren(...(d.requirements.length
    ? d.requirements.map(([id, what, verdict, detail]) =>
      item(verdict === "MISSING" ? null : verdict === "PASS", `${id}: ${what}`, detail))
    : [el("li", {}, "", el("span", { className: "note", textContent: "Checked as seeds finish." }))]));
}

const outcome = (r) => (r.error ? r.error : !r.docked ? "Did not dock" : r.aborted ? "Docked after an abort"
  : r.good ? "Docked" : r.outside.length ? `Docked, outside ${r.outside.join(", ")}` : "Docked, with errors");

function drawTable(d) {
  const head = el("tr", {}, ...["Seed", "Outcome", ...d.charts.map((c) => `${c.title} (${c.unit})`)]
    .map((t) => el("th", { textContent: t, scope: "col" })));
  $("table").replaceChildren(el("thead", {}, head), el("tbody", {}, ...d.rows.map((r) => el("tr", {},
    ...[r.seed, outcome(r), ...d.charts.map((c) => num(r[c.field], c.dec))]
      .map((t) => el("td", { textContent: t }))))));
}

// One seed

const label = (k) => k.replace(/_/g, " ");
const show = (v) => (Array.isArray(v) ? v.map(show).join(", ")
  : known(v) ? (Number.isInteger(v) ? String(v) : String(Number(v.toPrecision(4)))) : String(v ?? "–"));

function pairs(obj) {
  return el("dl", {}, ...Object.entries(obj).flatMap(([k, v]) =>
    [el("dt", { textContent: label(k) }), el("dd", { textContent: show(v) })]));
}

async function openCase(seed) {
  openSeed = seed;
  const run = data.run;
  $("case-title").textContent = `Seed ${seed}`;
  $("case-body").replaceChildren(el("p", { className: "note", textContent: "Loading" }));
  if (!$("case").open) $("case").showModal();
  let parts;
  try {
    const res = await fetch(`api/case?run=${encodeURIComponent(run)}&seed=${seed}`);
    if (!res.ok) throw new Error(res.status);
    const c = await res.json();
    parts = [el("p", { textContent: c.row ? outcome({ ...c.row, good: c.good, outside: c.outside }) : "No result yet." })];
    if (c.tail.length) parts.push(el("h3", { textContent: "End of the output" }), el("pre", { textContent: c.tail.join("\n") }));
    if (c.events.length) {
      parts.push(el("h3", { textContent: "Events" }),
        el("ol", { className: "events" }, ...c.events.map((t) => el("li", { textContent: t }))));
    }
    if (c.row) {
      const { dispersions, ...rest } = c.row;
      parts.push(el("h3", { textContent: "Results" }), pairs(rest));
      if (dispersions) parts.push(el("h3", { textContent: "Dispersions" }), pairs(dispersions));
    }
    parts.push(el("h3", { textContent: "Logs" }), el("code", { textContent: c.logs }));
  } catch {
    parts = [el("p", { textContent: "Could not load this seed. Close this and try again." })];
  }
  if (openSeed === seed) $("case-body").replaceChildren(...parts);
}

$("case-close").onclick = () => $("case").close();
$("case").addEventListener("close", () => { openSeed = null; });
$("case").addEventListener("click", (ev) => { if (ev.target === $("case")) $("case").close(); });

// Polling

function drawRuns(runs) {
  const want = ["", ...runs].join();
  const pick = $("run");
  if (pick.dataset.runs !== want) {
    pick.dataset.runs = want;
    pick.replaceChildren(el("option", { value: "", textContent: "Newest run" }),
      ...runs.map((r) => el("option", { value: r, textContent: runLabel(r) })));
  }
  pick.value = chosen;
}

function draw(d) {
  $("main").hidden = d.state === "none";
  $("empty").hidden = d.state !== "none";
  drawRuns(d.runs);
  if (d.state === "none") { $("state").textContent = ""; return; }
  document.title = `${d.outcomes.cases}${d.total ? `/${d.total}` : ""} Monte Carlo`;
  drawProgress(d);
  drawCurrent(d);
  // The rest changes only when a seed starts or finishes
  const key = [d.run, d.state, d.rows.length, d.seeds.length, d.current?.seed].join();
  if (key !== draw.key) {
    draw.key = key;
    drawSeeds(d);
    drawCharts(d);
    drawVerdicts(d);
    drawTable(d);
  }
}

async function poll() {
  clearTimeout(timer);
  const mine = ++request;
  try {
    const res = await fetch(`api/state?run=${encodeURIComponent(chosen)}`, { signal: AbortSignal.timeout(10000) });
    if (mine !== request) return;
    if (res.status === 404 && chosen) { chosen = ""; return void poll(); }   // the run was deleted
    if (!res.ok) throw new Error(res.status);
    const d = await res.json();
    if (mine !== request) return;
    data = d;
    lastOk = Date.now();
    $("lost").hidden = true;
    draw(d);
  } catch {
    if (mine !== request) return;
    $("lost").textContent = lastOk
      ? `Lost contact with the dashboard. Showing results from ${clock(lastOk / 1000)}. Retrying.`
      : "Can't reach the dashboard. Retrying.";
    $("lost").hidden = false;
  }
  timer = setTimeout(poll, POLL_MS);
}

// Under the console (/montecarlo/) the other pages exist; on its own they do not
if (location.pathname.startsWith("/montecarlo/")) {
  $("nav").hidden = false;
  $("served").hidden = false;
}

$("run").onchange = (ev) => { chosen = ev.target.value; poll(); };
// A phone suspends the page while locked: catch up as soon as it is back
document.addEventListener("visibilitychange", () => { if (!document.hidden) poll(); });
let resizing = 0;
addEventListener("resize", () => {
  clearTimeout(resizing);
  resizing = setTimeout(() => { if (data && data.state !== "none") drawCharts(data); }, 150);
});
poll();
