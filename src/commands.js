// Every user command in one place. Buttons, sliders and toggles only call these functions.
import { ARM_ZERO, LEG_NAMES } from './state.js';

const TOGGLES = {
  debugFrames: ['view', 'Debug frames'],
  wireframe: ['view', 'Wireframe'],
  sensorCones: ['view', 'Sensor cones'],
  droneFeed: ['view', 'Drone camera feed'],
  lidar: ['sensors', 'Lidar sweep'],
  thermal: ['sensors', 'Thermal scan'],
  searchLight: ['sensors', 'Search light'],
};

export function createCommands(store, { stage, environment, robot, arm, sensors, drone, telemetry, missions, step }) {
  const { state, say, log, reset } = store;
  const { locomotion } = robot;

  function startGait(mode, message) {
    missions.takeOver();
    robot.releaseLegs();
    locomotion.setMode(mode);
    log(message);
  }

  function pose(name, message) {
    missions.setPose(name);
    log(message);
  }

  // Manual arm input ends a running grab sequence, otherwise both would fight over the joints.
  function manualArm() {
    if (state.arm.scripted) missions.takeOver();
  }

  const leg = () => LEG_NAMES[state.selectedLeg].toLowerCase();

  return {
    report: (text) => say(text),

    // Robot state
    resetSimulation() {
      missions.reset();
      environment.resetDebris();
      reset();
      robot.reset();
      arm.reset();
      sensors.reset();
      drone.reset();
      telemetry.reset();
      stage.resetView();
      step(0); // refreshes joint angles and positions, so the sliders are right at once
    },
    zeroPose() {
      missions.takeOver();
      robot.releaseLegs();
      locomotion.setMode('idle');
      missions.setPose('stable');
      state.body.yaw = 0;
      arm.release();
      Object.assign(state.arm, ARM_ZERO);
      Object.assign(state.sensors, { headYaw: 0, headPitch: 0, mast: 0 });
      log('Zero pose: all joints returning to reference');
    },
    emergencyShutdown() {
      missions.shutdown();
      log('Emergency shutdown: motors and sensors offline', 'error');
    },
    reboot: () => missions.reboot(),
    setAutonomous: (enabled) => missions.setAutonomous(enabled),

    toggle(key, enabled) {
      const [group, label] = TOGGLES[key];
      state[group][key] = enabled;
      if (group === 'sensors') log(`${label} ${enabled ? 'started' : 'stopped'}`);
      else say(`${label} ${enabled ? 'on' : 'off'}`);
    },

    // Body
    setBody(key, value) {
      if (key === 'yaw' && state.gait.mode !== 'idle') {
        missions.takeOver();
        locomotion.setMode('idle');
      }
      state.body[key] = value;
    },
    lowCrawlPose: () => pose('crawl', 'Low crawl pose: body at 0.30 m'),
    highClearancePose: () => pose('high', 'High clearance pose: body at 0.95 m'),
    stableRescuePose: () => pose('stable', 'Stable rescue pose: body level at 0.60 m'),

    // Locomotion
    startWalk: () => startGait('walk', 'Walk cycle started: alternating tripod gait'),
    stopWalk() {
      missions.takeOver();
      locomotion.setMode('idle');
      log('Walk cycle stopped');
    },
    crawlForward() {
      missions.setPose('crawl');
      startGait('crawl', 'Crawling forward at 0.30 m');
    },
    rotateInPlace: () => startGait('rotate', 'Rotating in place'),
    obstacleClimb: () => missions.startClimb(),
    setGait(key, value) {
      state.gait[key] = value;
    },

    // Individual leg
    selectLeg(id) {
      state.selectedLeg = id;
      say(`${LEG_NAMES[id]} leg selected`);
    },
    setJoint: (joint, value) => robot.setJoint(state.selectedLeg, joint, value),
    liftFoot() {
      robot.liftFoot(state.selectedLeg);
      log(`Lifting ${leg()} foot`);
    },
    plantFoot() {
      robot.plantFoot(state.selectedLeg);
      log(`Planting ${leg()} foot`);
    },
    resetLeg() {
      robot.resetLeg(state.selectedLeg);
      log(`${LEG_NAMES[state.selectedLeg]} leg back to neutral stance`);
    },

    // Arm
    setArm(key, value) {
      manualArm();
      state.arm.wristPitch = 0;
      state.arm[key] = value;
    },
    openClaw() {
      manualArm();
      state.arm.claw = 1;
      log(arm.release() ? 'Claw open: debris dropped' : 'Claw open');
    },
    closeClaw() {
      manualArm();
      state.arm.claw = 0;
      log(arm.grab() ? 'Claw closed: debris gripped' : 'Claw closed');
    },
    grabDebris: () => missions.startGrab(),
    releaseDebris() {
      const holding = state.arm.holding;
      manualArm();
      arm.release();
      state.arm.claw = 1;
      if (holding) log('Debris released', 'ok');
      else say('Claw is empty: nothing to release', 'warn');
    },
    // Sensors
    setSensor(key, value) {
      state.sensors[key] = value;
    },
    // Demo strip: both scans on, or both off if they are already running
    scanDemo() {
      const on = !(state.sensors.lidar && state.sensors.thermal);
      state.sensors.lidar = state.sensors.thermal = on;
      log(on ? 'Lidar sweep and thermal scan started' : 'Lidar sweep and thermal scan stopped');
    },
    survivorScan: () => sensors.startScan(),
    markTarget: () => sensors.markTarget(),

    // Drone
    launchDrone: () => drone.launch(),
    recallDrone: () => drone.recall(),
    droneDemo: () => (state.drone.phase === 'docked' ? drone.launch() : drone.recall()),
    setOrbit(value) {
      state.drone.radius = value;
    },

    // Missions
    startMission: (id) => missions.startMission(id),
    autoStabilize: () => missions.autoStabilize(),
  };
}
