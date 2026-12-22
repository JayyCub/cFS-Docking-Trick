// Dashboard definition: add a box by adding an entry here and setting it in
// updateGnc() (console.js). `tip` is what shows on click: d = technical
// description, src = packet, th = what the colors mean. Plain-English text
// is in PLAIN.

export const STATE = 'GNC STATE packet, every GNC cycle';
export const HK    = 'GNC HK packet, 1 Hz';
export const LC    = 'LC HK packet';
export const NAV   = 'NAV HK packet, 1 Hz';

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
      { id: 'closing', label: 'Closing Speed', unit: 'm/s', hero: true, trend: true, dec: 3, bar: 0.30 / 0.35 * 100,
        limits: [{ v: 0.30, sev: 'red' }],
        tip: { d: 'Rate the range is shrinking; positive means closing. Bar spans 0 to 0.35 m/s; the tick marks the 0.30 m/s limit.', src: STATE,
               th: 'Green: closing within the limit. Red: over 0.30 m/s. Gray: not closing.' } },
      { id: 'lateral', label: 'Lateral Offset', unit: 'm', hero: true, trend: true, dec: 3, bar: 50,
        limits: [{ v: 0.10, sev: 'yellow' }, { v: 0.50, sev: 'red' }],
        tip: { d: 'Docking port offset from the centerline. Bar spans 0 to 1 m; the tick marks the 0.50 m gate.', src: STATE,
               th: 'Green: up to 0.10 m. Yellow: up to 0.50 m. Red: beyond 0.50 m.' } },
      { id: 'corridor', label: 'Corridor Used', unit: '%', hero: true, trend: true, dec: 0, bar: 100,
        limits: [{ v: 100, sev: 'red' }],
        tip: { d: 'Lateral offset as a percentage of the 0.50 m approach gate.', src: STATE,
               th: 'Green: inside the gate. Red: at or past it.' } },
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
      { id: 'stale', label: 'Telemetry Stale', unit: 's', limits: [{ v: 2, sev: 'yellow' }, { v: 5, sev: 'red' }],
        tip: { d: 'Consecutive 1 Hz HK periods with no SIM_STATE, counted once the link has been up. Input to the link-loss abort.', src: HK, th: 'Green: under 2 s. Yellow: 2 s or more. Red: 5 s or more.' } },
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
      { id: 'streak', label: 'Axial Under-Delivery', unit: 'cycles', limits: [{ v: 3, sev: 'red' }],
        tip: { d: 'Consecutive cycles the axial burn delivered under 50% of the predicted Δv.', src: STATE, th: 'Yellow: above 0. Red: 3 or more.' } },
      { id: 'overspeed', label: 'Overspeed Streak', unit: 'cycles', limits: [{ v: 5, sev: 'red' }],
        tip: { d: 'Cycles above the approach envelope. LC responds with HOLD.', src: STATE, th: 'Yellow: above 0. Red: 5 or more.' } },
      { id: 'corrstreak', label: 'Corridor Streak', unit: 'cycles', limits: [{ v: 5, sev: 'red' }],
        tip: { d: 'Cycles outside the cone inside the corridor check range. LC responds with ABORT.', src: STATE, th: 'Yellow: above 0. Red: 5 or more.' } },
      { id: 'drift', label: 'Free-Drift Closest', unit: 'm', limits: [{ v: 10, sev: 'yellow' }],
        tip: { d: 'Closest the port would come to the target port in free drift (CW prediction; 0 if NAV is invalid, shown as ---).', src: STATE, th: 'Green: 10 m or more. Yellow: under 10 m.' } },
      { id: 'cam', label: 'Abort Retreat Δv', unit: 'm/s',
        tip: { d: 'Retreat Δv delivered so far in DEPART. Shown during DEPART or when non-zero.', src: STATE, th: 'Red: in DEPART.' } },
    ],
  ], apRow: true },
  { title: 'Navigation', rows: [
    [
      { id: 'navrel', label: 'Relative Nav', wordy: true,
        tip: { d: 'State of the relative navigation solution.', src: NAV, th: 'Green: valid. Yellow: converging, degraded or no LIDAR fix.' } },
      { id: 'navatt', label: 'Attitude Source', wordy: true,
        tip: { d: 'Sensors currently feeding the attitude solution.', src: NAV, th: 'Green: star tracker. Yellow: LIDAR pose or gyro only. Red: lost.' } },
      { id: 'sigatt', label: 'σ Attitude', unit: '°', tip: { d: 'Filter 1-sigma attitude uncertainty.', src: NAV } },
      { id: 'sigpos', label: 'σ Position', unit: 'cm', tip: { d: 'Filter 1-sigma position uncertainty.', src: NAV } },
      { id: 'sigvel', label: 'σ Velocity', unit: 'mm/s', tip: { d: 'Filter 1-sigma velocity uncertainty.', src: NAV } },
      { id: 'innov', label: 'Last Innovation', unit: 'σ', limits: [{ v: 4, sev: 'yellow' }], tip: { d: 'Size of the latest filter innovation, in sigmas.', src: NAV, th: 'Yellow: above 4 σ.' } },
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
];

function attTip(axis) {
  return { d: `${axis} attitude error from the NAV quaternion.`, src: STATE,
           th: 'Green: under 2°. Yellow: under 6°. Red: 6° or more.' };
}

function attLimits() {
  return [{ v: 2, sev: 'yellow' }, { v: -2, sev: 'yellow' }, { v: 6, sev: 'red' }, { v: -6, sev: 'red' }];
}

export const PHASE_SEV = { IDLE: 'gray', CORRECT: 'yellow', APPROACH: 'cyan', DOCKED: 'green',
                    HOLD: 'purple', MANUAL: 'orange', DEPART: 'red' };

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
  corrstreak: 'How many steps the spacecraft has been outside the safe cone-shaped approach path.',
  drift: 'How close the spacecraft would get to the docking port if its thrusters stopped firing now.',
  cam: 'How much speed change has been applied so far while backing away from the target.',
  ap0: 'Automatically aborts the docking if data from the simulator stops arriving.',
  ap1: 'Automatically pauses the approach if the thrusters are not delivering the expected push.',
  ap2: 'Automatically aborts the docking if the spacecraft loses track of where it is during the approach.',
  ap3: 'Automatically pauses the approach if too many laser distance readings are being thrown out.',
  ap4: 'Automatically pauses the approach if the spacecraft is moving too fast.',
  ap5: 'Automatically aborts the docking if the spacecraft leaves the safe approach path.',

  navrel: 'Whether the spacecraft has a reliable estimate of its position relative to the target.',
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
};
