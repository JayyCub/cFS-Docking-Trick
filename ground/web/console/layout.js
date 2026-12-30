// SPDX-License-Identifier: Apache-2.0
// Dashboard definition: add a box by adding an entry here and setting it in
// updateGnc() (console.js). `tip` is what shows on click: d = technical
// description, src = packet, th = what the colors mean. Plain-English text
// is in PLAIN.

import { LIMITS as L } from './defs.js';

const ENV_TEXT = `${L.envelope_max_close_ms[0].toFixed(2)} m/s inside ${L.envelope_range_m[1]} m, ` +
  `rising to ${Math.max(...L.envelope_max_close_ms).toFixed(2)} m/s at ${L.envelope_range_m[2]} m and beyond`;

export const STATE = 'GNC STATE packet, every GNC cycle';
export const HK    = 'GNC HK packet, 1 Hz';
export const LC    = 'LC HK packet';
export const NAV   = 'NAV HK packet, 1 Hz';
export const SIMIO = 'SIM_IO HK packet, 1 Hz';
export const RCS   = 'RCS HK packet, 1 Hz';
export const SC    = 'SC HK packet, every 6.2 s';
export const HS    = 'HS HK packet, every 6 s';
export const DS    = 'DS HK packet, every 6.8 s';
export const CS    = 'CS HK packet, every 7.2 s';

export const FLAGS = [
  ['LINK_UP', 'Link Up', 'At least one SIM_STATE has been received since start.'],
  ['IN_CORRIDOR', 'In Corridor', 'The NAV port offset is inside the approach cone.'],
  ['HOLDPT1_ARMED', 'Hold Pt 1 Armed', 'The outer autonomous hold point has not been reached yet.'],
  ['HOLDPT2_ARMED', 'Hold Pt 2 Armed', 'The inner autonomous hold point has not been reached yet.'],
  ['CONTACT', 'Contact', 'Capture latches are engaged (mechanism switch).'],
  ['ABORT_LATCH', 'Abort Latch', 'ABORT is latched: guidance is inhibited until GO.'],
  ['BAD_CTRL', 'Bad Control', 'The last control output was non-finite, so the vehicle is coasting.'],
  ['NAV_INVALID', 'NAV Invalid', 'The NAV relative solution is unusable, so translation coasts.'],
];
export const BAD_FLAGS = new Set(['ABORT_LATCH', 'BAD_CTRL', 'NAV_INVALID']);

// Series are [sample key, legend label, color slot]. Each entity keeps one color
// across charts. Axial and lateral are separate charts because tens of meters
// on Z would flatten sub-meter X/Y on a shared axis.
const NAV_POS = 'NAV RelPos: chaser CoM minus target reference, LVLH (+Y radial). The chaser closes from −Z.';
const NAV_VEL = 'NAV relative velocity, LVLH (+Y radial).';
export const CHARTS = [
  { id: 'c_att', label: 'Attitude Error', unit: '°', dec: 2, minSpan: 2,
    series: [['pitch', 'Pitch', 1], ['yaw', 'Yaw', 2], ['roll', 'Roll', 3]],
    tip: { d: 'NAV quaternion attitude error about body X/Y/Z (pitch/yaw/roll).', src: STATE } },
  { id: 'c_pz', label: 'Axial Position (Z)', unit: 'm', dec: 2, minSpan: 1,
    series: [['pz', 'Z', 3]], tip: { d: NAV_POS, src: STATE } },
  { id: 'c_vz', label: 'Axial Velocity (Z)', unit: 'm/s', dec: 3, minSpan: 0.05,
    series: [['vz', 'Z', 3]], tip: { d: NAV_VEL, src: STATE } },
  { id: 'c_rate', label: 'Attitude Rate', unit: '°/s', dec: 3, minSpan: 0.5,
    series: [['wx', 'Pitch', 1], ['wy', 'Yaw', 2], ['wz', 'Roll', 3]],
    tip: { d: 'Gyro body rates about X/Y/Z (pitch/yaw/roll), converted to degrees per second.', src: STATE } },
  { id: 'c_lat', label: 'Lateral Position (X, Y)', unit: 'm', dec: 3, minSpan: 0.2,
    series: [['px', 'X', 1], ['py', 'Y', 2]], tip: { d: NAV_POS, src: STATE } },
  { id: 'c_vlat', label: 'Lateral Velocity (X, Y)', unit: 'm/s', dec: 3, minSpan: 0.02,
    series: [['vx', 'X', 1], ['vy', 'Y', 2]], tip: { d: NAV_VEL, src: STATE } },
];

export const LAYOUT = [
  { title: 'Approach', rows: [
    [
      { id: 'phase', label: 'Phase', hero: true, wordy: true, glyph: false, stats: ['In Phase', 'Previous', 'Changes'],
        tip: { d: 'Guidance phase in effect for this cycle.', src: STATE } },
      { id: 'range', label: 'Range', unit: 'm', hero: true, trend: true, dec: 2,
        tip: { d: 'NAV distance, docking port to docking port.', src: STATE } },
      { id: 'closing', label: 'Closing Speed', unit: 'm/s', hero: true, trend: true, dec: 3, bar: 0,
        limits: [],   // set per update: the envelope at the current range
        tip: { d: `Rate the range is shrinking; positive means closing. GNC's approach envelope (gnc_param_tbl.c) allows ${ENV_TEXT}; ` +
                  `above it in APPROACH or HOLD counts toward the LC overspeed HOLD. The bar's tick marks the envelope at the current range.`, src: STATE,
               th: `Green: within guidance's target (${L.envelope_guide_frac * 100}% of the envelope). Yellow: between that and the envelope. ` +
                   'Red: over the envelope. Gray: not closing.' } },
      { id: 'lateral', label: 'Lateral Offset', unit: 'm', hero: true, trend: true, dec: 3, bar: 50,
        limits: [{ v: L.lat_entry_m, sev: 'yellow' }],
        tip: { d: `Docking port offset from the centerline. Bar spans 0 to 1 m. GNC enters APPROACH only once the offset is ` +
                  `inside ${L.lat_entry_m.toFixed(2)} m (LatEntryThreshold_m) and steady; once on approach it reverts to CORRECT ` +
                  'only outside the corridor (see Corridor Used).', src: STATE,
               th: `Green: inside the ${L.lat_entry_m.toFixed(2)} m APPROACH entry gate. Yellow: outside it. ` +
                   'Red: outside the approach cone at this range.' } },
      { id: 'corridor', label: 'Corridor Used', unit: '%', hero: true, trend: true, dec: 0, bar: 100,
        limits: [{ v: 80, sev: 'yellow' }, { v: 100, sev: 'red' }],
        tip: { d: `Lateral offset as a percentage of what the ${L.cone_half_angle_deg}° approach cone allows at this range ` +
                  `(at least ${L.cone_min_lateral_m} m). Outside it inside ${L.corridor_check_range_m} m counts toward the LC corridor ABORT.`, src: STATE,
               th: 'Green: under 80% of the cone. Yellow: 80% to 100%. Red: outside the cone.' } },
      { id: 'pitch', label: 'Pitch Error', unit: '°', hero: true, trend: true, dec: 1, limits: attLimits(), tip: attTip('Pitch') },
      { id: 'yaw',   label: 'Yaw Error',   unit: '°', hero: true, trend: true, dec: 1, limits: attLimits(), tip: attTip('Yaw') },
      { id: 'roll',  label: 'Roll Error',  unit: '°', hero: true, trend: true, dec: 1, limits: attLimits(), tip: attTip('Roll') },
    ],
    FLAGS.map(([flag, label, d]) => ({
      id: 'flag_' + flag, label, flag: true, glyph: false,
      tip: { d, src: STATE, th: BAD_FLAGS.has(flag) ? 'Red when set.' : 'Green when set.' },
    })),
  ]},
  { title: 'Attitude, Position & Velocity', charts: CHARTS, rows: [] },
  { title: 'Link & Commanding', rows: [
    [
      { id: 'stale', label: 'Telemetry Stale', unit: 's', limits: [{ v: 1, sev: 'yellow' }, { v: L.stale_abort_s, sev: 'red' }],
        tip: { d: `Consecutive 1 Hz HK periods with no SIM_STATE, counted once the link has been up. LC watchpoint 0 trips at ${L.stale_abort_s} s ` +
                  'and actionpoint 0 starts RTS 2 (ABORT) on that sample, unless docked or already aborted.', src: HK,
               th: `Green: 0. Yellow: under ${L.stale_abort_s} s. Red: ${L.stale_abort_s} s or more, the link-loss ABORT threshold.` } },
      { id: 'lastrx', label: 'Last Packet', tip: { d: 'Ground receive time of the latest GNC packet.', src: 'Ground console clock' } },
      { id: 'udp', label: 'SIM_STATE Rx', tip: { d: 'SIM_STATE messages GNC has received.', src: HK } },
      { id: 'cycles', label: 'GNC Cycles', tip: { d: 'Lock-step control cycles run (SIM_STATEs accepted).', src: HK } },
      { id: 'cmdcnt', label: 'Cmds Accepted', tip: { d: 'Commands accepted by GNC_APP.', src: HK } },
      { id: 'cmderr', label: 'Cmd Errors', tip: { d: 'Commands rejected by GNC_APP.', src: HK, th: 'Red: any errors.' } },
    ],
  ]},
  { title: 'FDIR', id: 'fdir', rows: [
    [
      { id: 'lc', label: 'LC State', wordy: true, tip: { d: 'Limit Checker application state.', src: LC, th: 'Green: ACTIVE. Yellow: any other state.' } },
      { id: 'streak', label: 'Axial Under-Delivery', unit: 'cycles', limits: [{ v: L.under_delivery_cycles, sev: 'red' }],
        tip: { d: 'Consecutive cycles the axial burn delivered under 50% of the predicted Δv. In APPROACH, LC responds with HOLD.', src: STATE,
               th: `Yellow: above 0. Red: ${L.under_delivery_cycles} or more (LC watchpoint 3).` } },
      { id: 'overspeed', label: 'Overspeed Streak', unit: 'cycles', limits: [{ v: L.overspeed_cycles, sev: 'red' }],
        tip: { d: 'Cycles above the approach envelope. LC responds with HOLD.', src: STATE, th: `Yellow: above 0. Red: ${L.overspeed_cycles} or more (LC watchpoint 7).` } },
      { id: 'corrstreak', label: 'Corridor Streak', unit: 'cycles', limits: [{ v: L.corridor_cycles, sev: 'red' }],
        tip: { d: 'Cycles outside the cone inside the corridor check range. LC responds with ABORT.', src: STATE, th: `Yellow: above 0. Red: ${L.corridor_cycles} or more (LC watchpoint 8).` } },
      { id: 'navstreak', label: 'Nav Lost Streak', unit: 'cycles', limits: [{ v: L.nav_lost_hold_cycles, sev: 'red' }],
        tip: { d: 'Cycles without a usable relative solution under guidance, once it has been usable. LC responds with ABORT.', src: STATE, th: `Yellow: above 0. Red: ${L.nav_lost_cycles} or more in APPROACH, ${L.nav_lost_hold_cycles} in CORRECT and HOLD (LC watchpoints 5 and 11).` } },
      { id: 'attstreak', label: 'Attitude Lost Streak', unit: 'cycles', limits: [{ v: L.att_loss_cycles, sev: 'red' }],
        tip: { d: `Cycles with an attitude error above ${L.att_loss_deg}°, counted once Dragon has settled, or turning faster than ${(L.att_loss_rate_rads * 180 / Math.PI).toFixed(1)}°/s. LC responds with ABORT.`, src: STATE, th: `Yellow: above 0. Red: ${L.att_loss_cycles} or more (LC watchpoint 10).` } },
      { id: 'drift', label: 'Free-Drift Closest', unit: 'm', limits: [{ v: L.passive_safe_range_m, sev: 'yellow' }],
        tip: { d: 'Closest the port would come to the target port in free drift (CW prediction; 0 if NAV is invalid, shown as ---).', src: STATE,
               th: `Green: ${L.passive_safe_range_m} m or more (passively safe). Yellow: under ${L.passive_safe_range_m} m.` } },
      { id: 'cam', label: 'Abort Retreat Δv', unit: 'm/s',
        tip: { d: 'Retreat Δv delivered so far in DEPART, or in the burn that ends an undocking. Shown then or when non-zero.', src: STATE, th: 'Red: in DEPART.' } },
    ],
  ], apRow: true },
  { title: 'Navigation', rows: [
    [
      { id: 'navrel', label: 'Relative Nav', wordy: true,
        tip: { d: 'State of the relative navigation solution.', src: NAV, th: 'Green: valid. Yellow: converging, degraded or no fix.' } },
      { id: 'navsensor', label: 'Position Source', wordy: true,
        tip: { d: 'Sensor behind the position fix on the latest cycle. The docking camera takes over when the LIDAR gives no usable fix; relative GPS alone is not enough to dock on.',
               src: NAV, th: 'Green: LIDAR. Yellow: camera, relative GPS or none.' } },
      { id: 'navatt', label: 'Attitude Source', wordy: true,
        tip: { d: 'Sensors currently feeding the attitude solution.', src: NAV, th: 'Green: star tracker. Yellow: LIDAR pose or gyro only. Red: lost.' } },
      { id: 'navlvlh', label: 'LVLH Frame', wordy: true,
        tip: { d: 'Whether NAV holds a fresh ISS state vector, so the LVLH frame and the orbit rate are known. ' +
                  'A relative-GPS fix (shown when one was used this cycle) needs it.', src: NAV,
               th: 'Green: known. Yellow: no fresh ISS state vector.' } },
      { id: 'sigatt', label: 'σ Attitude', unit: '°', limits: [{ v: L.nav_max_att_sigma_rad * 180 / Math.PI, sev: 'red' }],
        tip: { d: 'Filter 1-sigma attitude uncertainty.', src: NAV, th: `Red: over ${(L.nav_max_att_sigma_rad * 180 / Math.PI).toFixed(2)}°, NAV's attitude-valid limit.` } },
      { id: 'sigpos', label: 'σ Position', unit: 'cm', limits: [{ v: L.nav_max_pos_sigma_m * 100, sev: 'red' }],
        tip: { d: 'Filter 1-sigma position uncertainty.', src: NAV, th: `Red: over ${L.nav_max_pos_sigma_m * 100} cm, NAV's relative-nav-valid limit.` } },
      { id: 'sigvel', label: 'σ Velocity', unit: 'mm/s', limits: [{ v: L.nav_max_vel_sigma_ms * 1000, sev: 'red' }],
        tip: { d: 'Filter 1-sigma velocity uncertainty.', src: NAV, th: `Red: over ${L.nav_max_vel_sigma_ms * 1000} mm/s, NAV's relative-nav-valid limit.` } },
      { id: 'innov', label: 'Last Innovation', unit: 'σ', limits: [{ v: 4, sev: 'yellow' }, { v: L.nav_gate_sigma, sev: 'red' }],
        tip: { d: 'Size of the latest filter innovation, in sigmas.', src: NAV,
               th: `Yellow: above 4 σ. Red: ${L.nav_gate_sigma} σ or more, outside NAV's gate (the fix was rejected).` } },
    ],
    [
      { id: 'gbias', label: 'Gyro Bias', wordy: true, sub: 'X / Y / Z, °/h', tip: { d: 'Estimated gyro bias per axis.', src: NAV } },
      { id: 'abias', label: 'Accel Bias', wordy: true, sub: 'X / Y / Z, µg', tip: { d: 'Estimated accelerometer bias per axis.', src: NAV } },
      { id: 'lidarok', label: 'LIDAR Used', tip: { d: 'LIDAR measurements accepted by the filter.', src: NAV } },
      { id: 'lidarrej', label: 'LIDAR Rejected', tip: { d: 'LIDAR measurements rejected by the filter.', src: NAV, th: 'Yellow: any rejected.' } },
      { id: 'lidarnone', label: 'LIDAR No Fix', tip: { d: 'Cycles with no LIDAR measurement available.', src: NAV } },
      { id: 'inits', label: 'Filter Inits', tip: { d: 'Times the navigation filter has initialized.', src: NAV, th: 'Yellow: more than 1.' } },
      { id: 'badread', label: 'Bad Readings', tip: { d: 'Sensor readings rejected as bad.', src: NAV, th: 'Yellow: any rejected.' } },
    ],
  ]},
  { title: 'Thrusters & Sim Link', rows: [
    [
      { id: 'rcsfire', label: 'Thrusters Firing', wordy: true, strip: 16,
        tip: { d: 'Thrusters RCS commanded open on the last cycle (LastFiredMask), numbered as in rcs_thr_tbl.c: ' +
                  'T00–T03 the forward cluster, T04–T15 the side pods.', src: RCS } },
      { id: 'rcssat', label: 'Saturated Requests',
        tip: { d: 'Impulse requests RCS had to scale down to fit the longest on-time a cycle allows (MaxOnTime_s).', src: RCS,
               th: 'Yellow: the count rose since the last packet.' } },
      { id: 'rcsmin', label: 'Min-Impulse Drops / Rounds', wordy: true,
        tip: { d: 'Thruster pulses below the minimum impulse bit: dropped (too small to fire) and rounded up to it.', src: RCS } },
      { id: 'rcsres', label: 'Allocation Residual',
        tip: { d: 'Size of request minus achieved impulse in the last solve. Mixed N·s and N·m·s units: watch its trend, not its value.', src: RCS } },
      { id: 'rcson', label: 'Longest On-Time', unit: 'ms', tip: { d: 'Longest thruster on-time commanded in the last cycle.', src: RCS } },
      { id: 'prop', label: 'Propellant Used', unit: 'kg',
        tip: { d: 'Flight software\'s estimate since the simulation started, from the on-times it commanded. It counts dead thrusters too.', src: RCS } },
      { id: 'propwin', label: 'Propellant, Last 60 s', unit: 'kg', limits: [{ v: L.prop_window_limit_kg, sev: 'red' }],
        tip: { d: `Propellant commanded over the last ${L.prop_window_cycles} control cycles. High use usually means the thrusters are fighting a failed one. It alerts only: you decide.`, src: RCS,
               th: `Red: went over ${L.prop_window_limit_kg} kg, until it falls back under 80 % of that.` } },
    ],
    [
      { id: 'siorx', label: 'SimLink Frames Rx', sub: 'SIM_STATE frames published',
        tip: { d: 'Valid SIM_STATE frames SIM_IO received from the simulator and published.', src: SIMIO } },
      { id: 'siobad', label: 'Bad Frames', sub: 'framing / CRC',
        tip: { d: 'Frames SIM_IO rejected: sync, version, type or length, and CRC failures.', src: SIMIO, th: 'Yellow: any.' } },
      { id: 'siogap', label: 'Sequence Gaps',
        tip: { d: 'Frames that skipped one or more sequence numbers, and sequence restarts (the sim went back to the start).', src: SIMIO,
               th: 'Yellow: any gap.' } },
      { id: 'siotx', label: 'Thruster Cmds Tx',
        tip: { d: 'THRUSTER_CMD frames SIM_IO sent back to the simulator, and send errors.', src: SIMIO, th: 'Red: any send error.' } },
      { id: 'siostale', label: 'Late Answers',
        tip: { d: 'Thruster commands that answered an older SIM_STATE than the newest one: the flight software fell behind the lock-step.', src: SIMIO,
               th: 'Yellow: any.' } },
    ],
  ]},
  { title: 'Onboard Services', rows: [
    [
      { id: 'scfdir', label: 'FDIR Sequences', wordy: true,
        tip: { d: 'Whether the stored command sequences LC starts on a fault (RTS 2 ABORT, 3 HOLD, 4 re-arm) are enabled. ' +
                  'SC loads every RTS disabled; the power-on RTS 1 enables them.', src: SC,
               th: 'Green: all enabled. Red: one is disabled, so its actionpoint would fire into nothing.' } },
      { id: 'scrts', label: 'RTS Running', wordy: true,
        tip: { d: 'Stored sequences executing now, and how many have been started.', src: SC, th: 'Yellow: a sequence is running.' } },
      { id: 'scerr', label: 'Sequence Errors', sub: 'start / command',
        tip: { d: 'RTS starts SC refused, and commands inside sequences that failed.', src: SC, th: 'Red: any.' } },
      { id: 'hsapps', label: 'Apps Alive', wordy: true,
        tip: { d: 'Mission apps HS watches (hs_amt.c). HS clears an app\'s bit when its execution counter stops for 10 cycles and sends an event.', src: HS,
               th: 'Green: all counting. Red: HS declared one hung.' } },
      { id: 'hscpu', label: 'CPU Load', unit: '%',
        tip: { d: 'HS average CPU utilisation, with the peak in the line below. --- where the platform does not measure it.', src: HS } },
      { id: 'hsreset', label: 'HS Resets', sub: 'performed / allowed',
        tip: { d: 'Processor resets HS has performed, against the limit it may perform.', src: HS, th: 'Yellow: any.' } },
      { id: 'dsrec', label: 'Flight Recorder', wordy: true,
        tip: { d: 'DS state and the files written (fdr_gnc, fdr_evs; tools/fdr_decode.py reads them).', src: DS,
               th: 'Green: enabled. Yellow: disabled. Red: a write error.' } },
      { id: 'dspkts', label: 'Packets Recorded', sub: 'passed the filter',
        tip: { d: 'Packets DS wrote, with the filtered and ignored counts below.', src: DS } },
      { id: 'cstables', label: 'Table Checksums', wordy: true,
        tip: { d: 'CS checksums the 20 tables that define the vehicle\'s behaviour in the background (cs_tablestbl.c). ' +
                  'A table that changes in memory without a table load is a miscompare; LC actionpoint 6 alerts on it.', src: CS,
               th: 'Green: checking, no miscompares. Yellow: table checking disabled. Red: a table no longer matches its reference.' } },
    ],
  ]},
];

function attTip(axis) {
  return { d: `${axis} attitude error from the NAV quaternion.`, src: STATE,
           th: `Green: under 2°. Yellow: under ${L.att_revert_deg}°. Red: ${L.att_revert_deg}° or more (GNC reverts APPROACH to CORRECT).` };
}

function attLimits() {
  const r = L.att_revert_deg;
  return [{ v: 2, sev: 'yellow' }, { v: -2, sev: 'yellow' }, { v: r, sev: 'red' }, { v: -r, sev: 'red' }];
}

export const PHASE_SEV = { IDLE: 'gray', CORRECT: 'yellow', APPROACH: 'cyan', DOCKED: 'green',
                    HOLD: 'purple', MANUAL: 'orange', DEPART: 'red', UNDOCK: 'cyan' };

// One plain-English sentence per box, for readers who didn't build this.
export const PLAIN = {
  phase: 'What the spacecraft is currently doing, such as lining up, moving in, pausing, or docked.',
  range: 'How far apart the two docking ports are.',
  closing: 'How fast the spacecraft is moving toward its target.',
  lateral: 'How far the spacecraft has strayed to the side of the straight line into the docking port.',
  corridor: 'How much of the allowed sideways room is being used, where 100% means it has reached the edge.',
  pitch: 'How far the spacecraft is tilted up or down from where it should be pointing.',
  yaw: 'How far the spacecraft is turned left or right from where it should be pointing.',
  roll: 'How far the spacecraft is twisted around its own centerline from where it should be.',

  flag_LINK_UP: 'SET means the flight computer has received data from the simulator since it started.',
  flag_IN_CORRIDOR: 'SET means the spacecraft is inside the safe cone-shaped path leading to the docking port.',
  flag_HOLDPT1_ARMED: 'SET means the spacecraft has not yet reached its first, farther planned stopping point.',
  flag_HOLDPT2_ARMED: 'SET means the spacecraft has not yet reached its second, closer planned stopping point.',
  flag_CONTACT: 'SET means the docking latches have caught and the two vehicles are connected.',
  flag_ABORT_LATCH: 'SET means an abort happened and the spacecraft will not guide itself again until it is told to GO.',
  flag_BAD_CTRL: 'SET means the flight computer produced an unusable thruster calculation, so the spacecraft is coasting.',
  flag_NAV_INVALID: 'SET means the spacecraft cannot currently trust its estimate of where it is relative to the target.',

  c_att: 'How far the spacecraft has been from pointing the right way over time.',
  c_pz: 'How far the spacecraft has been from the target along its main approach direction over time.',
  c_vz: 'How fast the spacecraft has been moving along its main approach direction over time.',
  c_rate: 'How quickly the spacecraft has been rotating over time.',
  c_lat: 'How far the spacecraft has been off to the side of, or above or below, its approach path over time.',
  c_vlat: 'How fast the spacecraft has been moving sideways or up and down over time.',

  stale: 'How long it has been since the flight computer last received fresh data from the simulator.',
  lastrx: 'The time this console last received an update from the guidance software.',
  udp: 'How many updates the flight computer has received from the simulator.',
  cycles: 'How many times the guidance software has run its steering calculations.',
  cmdcnt: 'How many commands from this console the guidance software has accepted.',
  cmderr: 'How many commands the guidance software has refused as invalid.',

  lc: 'Whether the automatic safety monitor is switched on and watching for problems.',
  streak: 'How many steps in a row a forward or backward thruster firing delivered far less push than expected.',
  overspeed: 'How many steps the spacecraft has been going faster than allowed during its approach.',
  navstreak: 'How many steps the spacecraft has gone without a trustworthy estimate of where it is.',
  corrstreak: 'How many steps the spacecraft has been outside the safe cone-shaped approach path.',
  drift: 'How close the spacecraft would get to the docking port if its thrusters stopped firing now.',
  cam: 'How much speed change has been applied so far while backing away from the target.',
  ap0: 'Automatically aborts the docking if data from the simulator stops arriving.',
  ap1: 'Automatically pauses the approach if the thrusters are not delivering the expected push.',
  ap2: 'Automatically aborts the docking if the spacecraft loses track of where it is.',
  ap3: 'Automatically pauses the approach if too many laser distance readings are being thrown out.',
  ap4: 'Automatically pauses the approach if the spacecraft is moving too fast.',
  ap5: 'Automatically aborts the docking if the spacecraft leaves the safe approach path.',

  navrel: 'Whether the spacecraft has a reliable estimate of its position relative to the target.',
  navsensor: 'Which sensor is measuring where the spacecraft is relative to the station right now.',
  navatt: 'Which sensors the spacecraft is using to work out which way it is pointing.',
  sigatt: 'How unsure the spacecraft is about which way it is pointing, where smaller is better.',
  sigpos: 'How unsure the spacecraft is about its position, where smaller is better.',
  sigvel: 'How unsure the spacecraft is about its speed, where smaller is better.',
  innov: 'How much the latest sensor reading disagreed with what the spacecraft expected, where smaller is better.',
  gbias: 'The estimated built-in error of the sensors that measure rotation.',
  abias: 'The estimated built-in error of the sensors that measure acceleration.',
  lidarok: 'How many laser distance readings the navigation software has accepted.',
  lidarrej: 'How many laser distance readings the navigation software has thrown out as unreliable.',
  lidarnone: 'How many times no laser distance reading was available.',
  inits: 'How many times the navigation software has started its position estimate from scratch.',
  badread: 'How many sensor readings have been discarded as bad.',
  navlvlh: 'Whether the spacecraft knows where the space station is in its orbit, which it needs to steer relative to it.',

  rcsfire: 'Which of the sixteen small steering rockets fired on the last step.',
  rcssat: 'How many times the steering rockets were asked for more push than they can give in one step.',
  rcsmin: 'How many rocket pulses were too short to fire, and how many were stretched to the shortest possible pulse.',
  rcsres: 'How far the rocket firing fell short of what guidance asked for, on the last step.',
  rcson: 'The longest any rocket was fired on the last step.',
  prop: 'How much fuel the flight computer thinks it has used since the start.',
  propwin: 'How much fuel went in the last minute. Too much usually means a steering rocket has failed.',
  siorx: 'How many updates the flight computer has received from the simulator over the network link.',
  siobad: 'How many updates from the simulator arrived damaged and were thrown away.',
  siogap: 'How many times updates from the simulator went missing in between.',
  siotx: 'How many thruster commands the flight computer has sent back to the simulator.',
  siostale: 'How many times the flight computer answered an update that was already out of date.',

  scfdir: 'Whether the automatic emergency responses are switched on and ready to run.',
  scrts: 'Which stored command sequences, such as an abort, are running right now.',
  scerr: 'How many times a stored command sequence failed to start or a command inside one failed.',
  hsapps: 'Whether every flight software program is still running normally.',
  hscpu: 'How busy the flight computer is.',
  hsreset: 'How many times the health monitor has restarted the flight computer.',
  dsrec: 'Whether the onboard data recorder is on and writing its files without errors.',
  dspkts: 'How many messages the onboard data recorder has saved.',
};
