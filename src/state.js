// Single source of truth. The 3D scene, sliders, telemetry and minimap all read this object.

export const LEG_IDS = ['FL', 'ML', 'RL', 'FR', 'MR', 'RR'];
export const LEG_NAMES = {
  FL: 'Front left', ML: 'Middle left', RL: 'Rear left',
  FR: 'Front right', MR: 'Middle right', RR: 'Rear right',
};
export const FAULT_LEG = 'ML';

// Slider ranges. Angles in degrees, lengths in meters.
export const LIMITS = {
  height: [0.25, 1.1], yaw: [-180, 180], pitch: [-30, 30], roll: [-30, 30],
  speed: [0, 100], stepHeight: [0, 100],
  hip: [-60, 60], knee: [0, 165], ankle: [-60, 150],
  shoulder: [-45, 110], elbow: [0, 150], wrist: [-180, 180],
  headYaw: [-150, 150], headPitch: [-40, 40], mast: [0, 1.5],
  orbit: [1.5, 5],
};

export const POSES = {
  stable: { height: 0.6, pitch: 0, roll: 0 },
  crawl: { height: 0.3, pitch: 0, roll: 0 },
  high: { height: 0.95, pitch: 0, roll: 0 },
};

export const ARM_STOWED = { base: 0, shoulder: 35, elbow: 95, wristPitch: 0, wrist: 0, claw: 0.35 };
export const ARM_ZERO = { base: 0, shoulder: 0, elbow: 0, wristPitch: 0, wrist: 0, claw: 0 };

const LOG_CAPACITY = 80;

function initialState() {
  return {
    time: 0,
    power: 'online', // online | shutdown | booting
    bootProgress: 0,
    autonomous: false,
    activity: null, // name of the running sequence
    mission: null, // { id, name, status: active | complete | incomplete }
    view: { debugFrames: false, wireframe: false, sensorCones: false, droneFeed: false },
    body: { ...POSES.stable, yaw: 0 }, // commanded pose
    pose: { x: 0, z: 0, heading: 0, height: POSES.stable.height }, // actual pose
    // mode: idle | walk | crawl | rotate | path. `stepping` stays true until all feet are back in place
    gait: { mode: 'idle', stepping: false, speed: 55, stepHeight: 45 },
    selectedLeg: 'FL',
    legs: Object.fromEntries(LEG_IDS.map((id) => [id, {
      status: 'grounded', // grounded | lifting | moving | error | idle
      manual: null, // commanded joint angles while the leg is under individual control
      angles: { hip: 0, lift: 0, knee: 0, ankle: 0 }, // actual joint angles
    }])),
    arm: { ...ARM_STOWED, holding: false, moving: false, scripted: false },
    sensors: { headYaw: 0, headPitch: 0, mast: 0, lidar: false, thermal: false, searchLight: false },
    scan: { active: false, progress: 0 },
    target: { located: false, marker: null, probability: 0, distance: 0 },
    drone: { phase: 'docked', radius: 2.5, x: 0, y: 0, z: 0 },
    fault: { active: false, recovering: false, severity: 0 },
    telemetry: {
      power: 98, motorTemp: 41, hydraulics: 210, cpu: 18, signal: 96, damage: 3, obstacleDensity: 0,
    },
    history: [], // activity samples for the bottom timeline
    log: [],
    logCount: 0,
    feedback: { level: 'info', text: 'Ready' },
  };
}

export function createStore() {
  const state = initialState();

  function say(text, level = 'info') {
    state.feedback = { level, text };
  }

  // level: info | ok | warn | error
  function log(text, level = 'info') {
    state.log.push({ time: state.time, level, text });
    if (state.log.length > LOG_CAPACITY) state.log.shift();
    state.logCount += 1;
    say(text, level);
  }

  function reset() {
    Object.assign(state, initialState());
    log('ARES OPUS initialized', 'ok');
  }

  reset();
  return { state, say, log, reset };
}

// The one mode label shown in the top bar and in the telemetry panel.
export function currentMode(state) {
  if (state.power === 'shutdown') return 'Shutdown';
  if (state.power === 'booting') return 'Rebooting';
  if (state.fault.recovering) return 'Stabilizing';
  if (state.fault.active) return 'System fault';
  if (state.mission?.status === 'active') return state.mission.name;
  if (state.activity) return state.activity;
  if (state.gait.mode === 'walk') return 'Walk cycle';
  if (state.gait.mode === 'crawl') return 'Crawl forward';
  if (state.gait.mode === 'rotate') return 'Rotate in place';
  if (state.mission) return `${state.mission.name}: ${state.mission.status}`;
  return 'Standby';
}

export function formatTime(seconds) {
  const s = Math.floor(seconds);
  const two = (n) => String(n).padStart(2, '0');
  return `${two(Math.floor(s / 3600))}:${two(Math.floor(s / 60) % 60)}:${two(s % 60)}`;
}
