// SPDX-License-Identifier: Apache-2.0
// What a key pressed with the 3D view focused does (viewer.js). No DOM here:
// tests/viewer/console_ui.test.mjs.
//
// Full page: every key is a hand-controller key, a camera or the debug view.
// Inside the console (embed): the hand controllers have to be taken first.
// Until then letters are the console's shortcuts, so G, H and A still mean
// GO, HOLD and ABORT after a click on the view; once taken they fly the
// vehicle, the console's shortcuts are off, and Esc gives them back.

export const CAMERAS = ['chase', 'dock', 'iss', 'wide', 'free'];    // keys 1-5

// -> 'camera' | 'debug' | 'stick' | 'release' | 'console' | 'ignore'
export function routeKey(e, { embed = false, armed = false } = {}) {
  const camera = e.key.length === 1 && e.key >= '1' && e.key <= String(CAMERAS.length);
  if (!embed || armed) {
    if (embed && e.key === 'Escape') return 'release';
    if (camera) return 'camera';
    return e.key === 'g' || e.key === 'G' ? 'debug' : 'stick';
  }
  if (e.ctrlKey || e.metaKey || e.altKey) return 'ignore';
  if (camera) return 'camera';
  return /^[a-z]$/i.test(e.key) ? 'console' : 'ignore';
}
