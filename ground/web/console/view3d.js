// SPDX-License-Identifier: Apache-2.0
// The 3D view as a box among the console's: /viewer/?embed=1 in a same-origin
// frame. It can be hidden (the frame is removed, so nothing renders), made
// smaller or larger, and moved between the sections; the choice is kept in
// localStorage under "view3d". The functions above "Page" have no DOM in them
// (tests/viewer/console_ui.test.mjs).

export const SIZES = { s: 'Small', m: 'Medium', l: 'Large' };
export const NARROW = '(max-width: 860px)';      // console.css's phone layout

// What to show from a saved (or missing, or damaged) setting. First visit:
// shown at the top, except on a narrow screen, where it would push the numbers
// off the page and load the models unasked.
export function parsePrefs(raw, narrow) {
  let saved = null;
  try { saved = JSON.parse(raw); } catch {}
  return {
    shown: typeof saved?.shown === 'boolean' ? saved.shown : !narrow,
    size: Object.hasOwn(SIZES, saved?.size) ? saved.size : 'm',
    at: Number.isInteger(saved?.at) && saved.at >= 0 ? saved.at : 0,   // sections above it
  };
}

// ---------------------------------------------------------------------------
// Page
// ---------------------------------------------------------------------------
const IDLE_HINT = 'Console shortcuts work here. Use "Take hand controls" in the view to fly with the keyboard.';
const ARMED_HINT = 'Keys are flying Dragon. G, H, A and the other console shortcuts are off until you press Esc.';

// tiles: the scrolling box holding the sections, already built; toggle: the
// button that shows and hides the view.
export function initView3d(tiles, toggle) {
  const others = [...tiles.querySelectorAll(':scope > .section')];
  let raw = null;
  try { raw = localStorage.getItem('view3d'); } catch {}
  const prefs = parsePrefs(raw, matchMedia(NARROW).matches);
  prefs.at = Math.min(prefs.at, others.length);

  const section = document.createElement('section');
  section.className = 'section view3d';
  section.setAttribute('aria-label', '3D view');
  section.innerHTML =
    '<div class="v3-head"><span class="section-title">3D view</span>' +
    '<span class="v3-group" role="group" aria-label="Size">' +
    Object.entries(SIZES).map(([k, name]) =>
      `<button type="button" data-size="${k}" aria-label="${name}" title="${name}">${k.toUpperCase()}</button>`).join('') +
    '</span>' +
    '<button type="button" data-move="-1" aria-label="Move the 3D view up" title="Move up">&#9650;</button>' +
    '<button type="button" data-move="1" aria-label="Move the 3D view down" title="Move down">&#9660;</button>' +
    '<a href="/viewer/">Full page</a>' +
    '<button type="button" data-hide>Hide</button></div>' +
    '<p class="v3-hint" role="status"></p><div class="v3-body"></div>';
  const body = section.querySelector('.v3-body');
  const hint = section.querySelector('.v3-hint');
  tiles.insertBefore(section, others[0] ?? null);

  let frame = null;
  const armed = (on) => {
    hint.textContent = on ? ARMED_HINT : IDLE_HINT;
    section.classList.toggle('armed', on);
  };
  window.view3dArmed = armed;      // the framed viewer calls this

  // Order the sections by moving the others around the view: moving the frame
  // itself would reload it.
  function place() {
    others.forEach((s, i) => {
      if (i < prefs.at) tiles.insertBefore(s, section);
      else tiles.appendChild(s);
    });
    section.querySelector('[data-move="-1"]').disabled = prefs.at === 0;
    section.querySelector('[data-move="1"]').disabled = prefs.at === others.length;
  }

  function apply() {
    section.hidden = !prefs.shown;
    section.dataset.size = prefs.size;
    toggle.textContent = prefs.shown ? 'Hide 3D view' : 'Show 3D view';
    toggle.setAttribute('aria-pressed', String(prefs.shown));
    section.querySelectorAll('[data-size]').forEach(b =>
      b.setAttribute('aria-pressed', String(b.dataset.size === prefs.size)));
    if (prefs.shown && !frame) {
      frame = document.createElement('iframe');
      frame.title = '3D view of Dragon and the ISS';
      frame.src = '/viewer/?embed=1';
      body.appendChild(frame);
    } else if (!prefs.shown && frame) {
      frame.contentWindow?.rpodEmbed?.release();   // centre the sticks before it goes
      frame.remove();
      frame = null;
    }
    if (!prefs.shown) armed(false);
  }

  function change(update) {
    Object.assign(prefs, update);
    apply();
    try { localStorage.setItem('view3d', JSON.stringify(prefs)); } catch {}
  }

  toggle.addEventListener('click', () => change({ shown: !prefs.shown }));
  section.querySelector('.v3-head').addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    if (b.dataset.size) change({ size: b.dataset.size });
    else if (b.dataset.move) {
      change({ at: Math.min(others.length, Math.max(0, prefs.at + Number(b.dataset.move))) });
      place();
      if (b.disabled) section.querySelector('[data-move]:not(:disabled)')?.focus();
      section.scrollIntoView({ block: 'nearest' });
    } else if ('hide' in b.dataset) {
      change({ shown: false });
      toggle.focus();
    }
  });

  armed(false);
  place();
  apply();
}
