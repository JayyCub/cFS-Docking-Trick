// SPDX-License-Identifier: Apache-2.0
// Choosing a scenario: what is being flown, the list (GET /scenarios) and
// asking run.sh to restart with another (POST /scenario), which discards the
// current flight and so takes two presses. The functions above "Page" have no
// DOM in them (tests/viewer/console_ui.test.mjs).

export const ENDING = { dock: 'expected to dock', hold: 'expected to stop and hold', abort: 'expected to abort',
                        hover: 'expected to stay off the port until you abort',
                        depart: 'starts docked, expected to undock and leave' };
export const CANNOT_RESTART = 'This console cannot restart the simulation. Start everything with ./run.sh to ' +
  'change scenario from here, or use ./run.sh --scenario <name>.';

const byName = (data, name) => data?.scenarios.find(s => s.name === name);

// The line above the boxes. restart: the console state's {name} while one runs.
export function barText(data, restart) {
  if (!data) return 'Scenario: loading';
  if (restart) return `Restarting with ${byName(data, restart.name)?.title ?? restart.name}`;
  const s = byName(data, data.current);
  if (s) return `Scenario: ${s.title} (${ENDING[s.expect] ?? s.expect})`;
  return data.can_restart ? 'Scenario: not started yet' : 'Scenario: not known to this console';
}

// Why the restart button is disabled, or "" if it is not.
export function blockedReason(data, restart) {
  if (!data) return 'The scenario list has not loaded.';
  if (!data.can_restart) return CANNOT_RESTART;
  if (restart || data.pending) return 'A restart is already under way.';
  return '';
}

// ---------------------------------------------------------------------------
// Page
// ---------------------------------------------------------------------------
export function initScenario() {
  const $ = (id) => document.getElementById(id);
  const dlg = $('scenario'), list = $('scn-list'), go = $('scn-restart'), confirm = $('scn-confirm');
  let data = null, restart = null, chosen = null;

  function render() {
    $('scn-now').textContent = barText(data, restart);
    $('restart-note').hidden = !restart;
    $('restart-note').textContent = restart
      ? `${barText(data, restart)}. The numbers below are from the flight being discarded. Wait for new ` +
        'telemetry (the badge reads LIVE) before commanding. This can take a minute or more.' : '';
    if (!dlg.open) return;
    const why = blockedReason(data, restart);
    go.disabled = !!why || !chosen;
    $('scn-why').textContent = why;
    if (why) showConfirm(false);
    for (const tag of list.querySelectorAll('.scn-flying')) tag.hidden = tag.dataset.name !== data?.current || !!restart;
  }

  function showConfirm(on) {
    confirm.hidden = !on;
    go.hidden = on;
  }

  function buildList() {
    if (!data || list.childElementCount) return;
    chosen ??= data.current ?? data.scenarios[0]?.name;
    for (const s of data.scenarios) {
      const label = document.createElement('label');
      const radio = Object.assign(document.createElement('input'), { type: 'radio', name: 'scn', value: s.name });
      radio.checked = s.name === chosen;
      radio.addEventListener('change', () => { chosen = s.name; $('scn-result').textContent = ''; showConfirm(false); });
      const title = Object.assign(document.createElement('b'), { textContent: s.title });
      const flying = Object.assign(document.createElement('em'), { className: 'scn-flying', textContent: 'flying now' });
      flying.dataset.name = s.name;
      const summary = Object.assign(document.createElement('span'), { textContent: s.summary });
      const ending = Object.assign(document.createElement('small'), { textContent: ENDING[s.expect] ?? s.expect });
      const text = document.createElement('div');
      text.append(title, ' ', flying, summary, ending);
      label.append(radio, text);
      list.appendChild(label);
    }
  }

  async function refresh() {
    try {
      const res = await fetch('/scenarios', { cache: 'no-store' });
      if (res.ok) data = await res.json();
    } catch {}                 // the link badge already says the server is gone
    if (dlg.open) buildList();
    render();
  }

  $('scn-open').addEventListener('click', () => {
    list.replaceChildren();
    chosen = data?.current ?? null;
    $('scn-result').textContent = '';
    showConfirm(false);
    dlg.showModal();
    buildList();
    render();
    refresh();
  });
  $('scn-close').addEventListener('click', () => dlg.close());
  dlg.addEventListener('click', (e) => { if (e.target === dlg) dlg.close(); });   // backdrop
  go.addEventListener('click', () => {
    $('scn-confirm-text').textContent =
      `Discard the current flight and restart with ${byName(data, chosen)?.title ?? chosen}?`;
    showConfirm(true);
    $('scn-no').focus();                    // the safe answer
  });
  $('scn-no').addEventListener('click', () => { showConfirm(false); go.focus(); });
  $('scn-yes').addEventListener('click', async () => {
    showConfirm(false);
    let status;
    try {
      const res = await fetch('/scenario', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ name: chosen }),
      });
      status = (await res.json()).status;
    } catch (e) {
      status = `ERROR: ${e}`;
    }
    if (status === 'OK') dlg.close();
    else $('scn-result').textContent = status;
    refresh();
  });

  refresh();
  setInterval(refresh, 5000);      // run.sh names the scenario after the console is up
  return {
    // the console state's restart field changed
    setRestart(value) {
      restart = value ?? null;
      render();
      refresh();
    },
  };
}
