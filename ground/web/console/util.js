// SPDX-License-Identifier: Apache-2.0
// Formatting and DOM helpers shared by the console modules.

export function setText(node, text) {
  if (node && node.textContent !== text) node.textContent = text;
}

export function summarize(points) {
  const vals = points.map(p => p.v);
  return { min: Math.min(...vals), max: Math.max(...vals), avg: vals.reduce((a, b) => a + b, 0) / vals.length };
}

export function fmtDur(s) {
  if (s < 60) return `${Math.floor(s)} s`;
  return `${Math.floor(s / 60)}m ${String(Math.floor(s % 60)).padStart(2, '0')}s`;
}

export function fmtSgn(v, dec) {
  return (v >= 0 ? '+' : '') + v.toFixed(dec);
}

export function esc(s) {
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');
}
