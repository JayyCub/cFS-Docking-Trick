// SPDX-License-Identifier: Apache-2.0
// Marks at the nozzles of weak and dead Dracos: a cross and "DEAD", or a
// triangle and the percentage, so that the two differ by more than colour.

import * as THREE from 'three';

// What to draw at a thruster, or null. health and enabled may be missing (a
// recording made before they were reported): then the thruster counts as well.
// T00-T03 are switched off in every flight, so they are never marked.
export function markFor(i, health, enabled) {
  if (i < 4) return null;
  const percent = Math.round((health ?? 1) * 1000) / 10;
  if (enabled === 0 || percent <= 0) return { kind: 'dead', label: 'DEAD' };
  return percent < 100 ? { kind: 'weak', label: `${percent}%` } : null;
}

function draw(name, { kind, label }) {
  const c = Object.assign(document.createElement('canvas'), { width: 256, height: 96 }), g = c.getContext('2d');
  const color = kind === 'dead' ? '#ff6b6b' : '#ffb35c';
  g.fillStyle = 'rgba(10, 14, 22, 0.8)';
  g.fillRect(0, 0, 256, 96);
  g.strokeStyle = g.fillStyle = color;
  g.lineWidth = kind === 'dead' ? 10 : 6;
  g.strokeRect(3, 3, 250, 90);
  g.beginPath();
  if (kind === 'dead') { g.moveTo(22, 26); g.lineTo(66, 70); g.moveTo(66, 26); g.lineTo(22, 70); }
  else { g.moveTo(44, 24); g.lineTo(70, 70); g.lineTo(18, 70); g.closePath(); }
  g.stroke();
  g.font = '600 34px ui-monospace, Menlo, Consolas, monospace';
  g.textBaseline = 'middle';
  g.fillText(name, 86, 30);
  g.fillText(label, 86, 68);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

// Where the mark for a nozzle at p goes: out from the hull, each group a step
// further, because the nozzles of the three groups share pods.
export function markPosition(i, [x, y, z]) {
  const r = Math.hypot(x, y) || 1, out = 1 + (0.3 + 0.45 * Math.max(0, Math.floor((i - 4) / 4))) / r;
  return [x * out, y * out, z];
}

// One mark per [position, force direction]. Returns { objects,
// setPosition(i, p), set(i, health, enabled) }; textures are drawn on change.
export function buildThrusterMarks(thrusters) {
  const marks = thrusters.map(([pos], i) => {
    // drawn over the hull: a nozzle on the far side is marked too
    const s = new THREE.Sprite(new THREE.SpriteMaterial({ depthTest: false, depthWrite: false, toneMapped: false }));
    s.scale.set(1.1, 0.41, 1);
    s.position.set(...markPosition(i, pos));
    s.renderOrder = 10;
    s.visible = false;
    return { s, shown: '' };
  });
  return {
    objects: marks.map((m) => m.s),
    setPosition(i, p) { marks[i].s.position.set(...markPosition(i, [p.x, p.y, p.z])); },
    set(i, health, enabled) {
      const m = marks[i], mark = markFor(i, health, enabled), key = mark ? mark.label : '';
      if (!m || m.shown === key) return;
      m.shown = key;
      m.s.visible = !!mark;
      if (!mark) return;
      m.s.material.map?.dispose();
      m.s.material.map = draw(`T${String(i).padStart(2, '0')}`, mark);
      m.s.material.needsUpdate = true;
    },
  };
}
