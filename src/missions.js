// Demos, mission presets, autonomous patrol, fault handling and power states.
import { ARM_STOWED, POSES } from './state.js';
import { CLIMB, DEBRIS_SIZE, ZONES } from './environment.js';
import { angleDelta } from './robot/kinematics.js';
import { Vector3 } from 'three';

const HUB = { x: 0, z: 0 };
const HUB_RADIUS = 2.4; // outside of it, routes to another side lead through the clear center
// Gates at both ends of the climb slabs: whoever passes an `edge` walks straight through its gate,
// so the outer feet stay off the rubble beside the slabs.
const GATES = [{ ...CLIMB.start, edge: CLIMB.start.x - 0.5 }, { ...CLIMB.end, edge: CLIMB.end.x + 0.5 }];
const BOOT_SECONDS = 3.2;
const CLIMB_HEIGHT = 0.72; // body and step height of the climb demo
const CLIMB_STEP = 75;
const PATROL = [{ x: 0.9, z: 0.6 }, { x: -0.7, z: 0.9 }, { x: -0.9, z: -0.8 }, { x: 0.8, z: -0.9 }];

const FAULT_WARNINGS = [
  [0.25, 'Warning: left middle leg torque spike', 'error'],
  [0.45, 'Warning: motor temperature rising', 'warn'],
  [0.65, 'Warning: gait instability, load shifting to right side', 'warn'],
  [0.9, 'Critical: left middle leg overload. Auto Stabilize recommended', 'error'],
];
const BOOT_MESSAGES = [
  [0.25, 'Self-test: 18 leg joints responding'],
  [0.6, 'Sensor calibration complete'],
];

// Runs one scripted sequence at a time. A script is a generator that yields either
// a number of seconds or a function that returns true once the step is finished.
function createSequencer(state) {
  let script = null;
  let wait = null;
  return {
    start(name, generator) {
      this.cancel();
      script = generator;
      state.activity = name;
    },
    cancel() {
      script?.return(); // runs the `finally` blocks of the script
      script = wait = state.activity = null;
    },
    update(dt) {
      if (!script) return;
      if (typeof wait === 'number') {
        wait -= dt;
        if (wait > 0) return;
      } else if (wait && !wait()) return;
      const running = script;
      const { value, done } = script.next();
      if (script !== running) return; // the step started another script
      if (done) script = wait = state.activity = null;
      else wait = value;
    },
  };
}

export function createMissions(store, { environment, robot, arm, sensors, drone }) {
  const { state, log } = store;
  const { locomotion } = robot;
  const sequencer = createSequencer(state);
  let warnings = 0;
  let bootStep = 0;

  // --- Building blocks ------------------------------------------------------
  const setPose = (name) => Object.assign(state.body, POSES[name]);
  const setSensors = (active) => Object.assign(state.sensors, { lidar: false, thermal: false, searchLight: false, ...active });
  const headingTo = (from, to) => Math.atan2(to.x - from.x, to.z - from.z);

  function travel(point, heading) {
    robot.releaseLegs();
    const { pose } = state;
    const outside = (p) => Math.hypot(p.x, p.z) > HUB_RADIUS;
    const otherSide = Math.abs(angleDelta(headingTo(HUB, pose), headingTo(HUB, point))) > 0.5;
    const via = GATES.filter(({ edge }) => (pose.x < edge) !== (point.x < edge));
    if (outside(pose) && outside(point) && otherSide) via.unshift(HUB);
    if (point.x > pose.x) via.reverse(); // listed from the center to the far side
    locomotion.follow([...via, point], heading);
    return locomotion.standing;
  }

  function goToZone(id) {
    const { station, focus } = ZONES[id];
    return travel(station, headingTo(station, focus));
  }

  // Ends the running script and stops the robot, for example because the user takes over manually.
  function takeOver() {
    sequencer.cancel();
    if (state.autonomous) {
      state.autonomous = false;
      log('Autonomous mode off: manual control');
    }
    if (state.mission?.status === 'active') log(`${state.mission.name} aborted: manual control`, 'warn');
    clearMission();
    locomotion.setMode('idle');
  }

  function clearMission() {
    state.mission = null;
    environment.setZone(null);
  }

  // Looks around with the sensor head until the user moves it.
  function* lookAround(angles, seconds) {
    for (const yaw of angles) {
      state.sensors.headYaw = yaw;
      yield seconds;
      if (state.sensors.headYaw !== yaw) return;
    }
  }

  // --- Demos ----------------------------------------------------------------
  // Returns false if the block could not be gripped.
  function* grabDebris() {
    const { debris } = environment;
    const position = new Vector3().copy(debris.position);
    try {
      state.arm.scripted = true;
      log('Debris removal sequence started');
      robot.releaseLegs();
      setPose('stable');
      if (arm.release()) yield 0.6; // put down whatever the claw is holding
      yield robot.settled;
      if (!arm.canReach(position.copy(debris.position))) {
        log('Approaching debris');
        const heading = headingTo(state.pose, position);
        yield travel({ x: position.x - Math.sin(heading) * 1.5, z: position.z - Math.cos(heading) * 1.5 }, heading);
      }
      yield 0.4;
      state.arm.claw = 1;
      const above = position.clone().setY(position.y + 0.26);
      yield () => arm.reach(above);
      yield () => arm.reach(position);
      state.arm.claw = 0.5;
      yield 0.55;
      if (!arm.grab()) {
        log('Grip failed: debris out of reach', 'warn');
        return false;
      }
      log('Debris gripped');
      above.y = position.y + 0.42;
      yield () => arm.reach(above);

      // Put it down on the other side of the robot front.
      const side = state.arm.base < -10 ? 1 : -1;
      const angle = state.pose.heading + side * 0.84;
      const drop = new Vector3(
        state.pose.x + Math.sin(state.pose.heading) * 0.7 + Math.sin(angle) * 0.82, position.y + 0.4,
        state.pose.z + Math.cos(state.pose.heading) * 0.7 + Math.cos(angle) * 0.82);
      yield () => arm.reach(drop);
      drop.y = environment.heightAt(drop.x, drop.z) + DEBRIS_SIZE / 2 + 0.015;
      yield () => arm.reach(drop);
      state.arm.claw = 1;
      arm.release();
      log('Debris released: path clear', 'ok');
      yield 0.35;
      drop.y += 0.3;
      yield () => arm.reach(drop);
      return true;
    } finally {
      arm.release();
      Object.assign(state.arm, ARM_STOWED, { scripted: false });
    }
  }

  function* climb() {
    const stepHeight = state.gait.stepHeight;
    const crossing = [CLIMB.start, CLIMB.top, CLIMB.end];
    if (state.pose.x < CLIMB.top.x) crossing.reverse(); // from the far side, climb back
    const heading = headingTo(crossing[0], crossing[1]);
    try {
      log('Obstacle climb started: approaching concrete slabs');
      Object.assign(state.body, { height: CLIMB_HEIGHT, pitch: 0, roll: 0 });
      state.gait.stepHeight = CLIMB_STEP;
      yield travel(crossing[0], heading);
      yield travel(crossing[1], heading);
      log('Obstacle crest reached: 0.26 m', 'ok');
      yield 1;
      yield travel(crossing[2], heading);
      log('Obstacle climb complete', 'ok');
    } finally {
      // Values the user has changed in the meantime stay as they are
      if (state.gait.stepHeight === CLIMB_STEP) state.gait.stepHeight = stepHeight;
      if (state.body.height === CLIMB_HEIGHT) setPose('stable');
    }
  }

  function* patrol() {
    log('Autonomous patrol started');
    state.sensors.lidar = true;
    for (let i = 0; ; i = (i + 1) % PATROL.length) {
      const next = PATROL[i];
      yield travel(next, headingTo(next, environment.target));
      log(`Patrol waypoint ${i + 1} reached`);
      if (!state.target.located) {
        sensors.startScan();
        yield () => !state.scan.active;
      } else yield 1;
    }
  }

  // --- Mission presets ------------------------------------------------------
  const missions = {
    tunnel: {
      name: 'Tunnel Inspection', zone: 'tunnel',
      * run() {
        setPose('stable');
        setSensors({ lidar: true, searchLight: true });
        Object.assign(state.sensors, { headYaw: 0, headPitch: -6, mast: 0 });
        log('Search light on, lidar mapping tunnel mouth');
        yield travel({ x: 0, z: -2.7 }, Math.PI);
        setPose('crawl');
        log('Low clearance: body lowered to 0.30 m');
        yield goToZone('tunnel');
        yield* lookAround([35, -35, 0], 0.9);
        log('Tunnel blocked after 4 m: rubble at far end', 'warn');
      },
    },
    warehouse: {
      name: 'Collapsed Warehouse', zone: 'warehouse',
      * run() {
        setPose('high');
        setSensors({ lidar: true, searchLight: true });
        Object.assign(state.sensors, { headYaw: 0, headPitch: 0, mast: 1.2 });
        log('High clearance pose, camera mast extended to 1.2 m');
        yield goToZone('warehouse');
        yield* lookAround([40, -40, 0], 1);
        log(`Rack structure mapped: obstacle density ${Math.round(state.telemetry.obstacleDensity)} %`, 'ok');
      },
    },
    survivor: {
      name: 'Survivor Search', zone: 'survivor',
      * run() {
        setPose('stable');
        setSensors({ thermal: true, lidar: true });
        Object.assign(state.sensors, { headYaw: 0, headPitch: -4, mast: 0.6 });
        log('Thermal imaging and lidar active');
        yield goToZone('survivor');
        sensors.startScan();
        yield () => !state.scan.active;
        if (state.scan.progress < 1) return false;
        sensors.markTarget();
        return true;
      },
    },
    debris: {
      name: 'Debris Removal', zone: 'debris',
      * run() {
        setSensors({ searchLight: true });
        Object.assign(state.sensors, { headYaw: 0, headPitch: -22, mast: 0.3 });
        return yield* grabDebris();
      },
    },
    systems: {
      name: 'System Failure Test', zone: 'systems',
      * run() {
        setPose('stable');
        setSensors({ lidar: true });
        Object.assign(state.sensors, { headYaw: 0, headPitch: 0, mast: 0 });
        state.gait.speed = 45;
        robot.releaseLegs();
        locomotion.setMode('walk');
        Object.assign(state.fault, { active: true, recovering: false, severity: 0.25 });
        warnings = 0;
        yield () => !state.fault.active;
      },
    },
  };

  function* withStatus(mission) {
    const failed = (yield* mission.run()) === false;
    state.mission.status = failed ? 'incomplete' : 'complete';
    log(`${mission.name} ${state.mission.status}`, failed ? 'warn' : 'ok');
  }

  // --- Fault and power ------------------------------------------------------
  function updateFault(dt) {
    const { fault } = state;
    if (!fault.active) return;
    if (fault.recovering) {
      fault.severity = Math.max(0, fault.severity - dt / 2.6);
      if (fault.severity > 0) return;
      fault.active = fault.recovering = false;
      log('Stabilization confirmed: all legs nominal', 'ok');
      return;
    }
    fault.severity = Math.min(1, fault.severity + dt / 9);
    while (warnings < FAULT_WARNINGS.length && fault.severity >= FAULT_WARNINGS[warnings][0]) {
      const [, text, level] = FAULT_WARNINGS[warnings];
      log(text, level);
      warnings += 1;
    }
  }

  function updateBoot(dt) {
    if (state.power !== 'booting') return;
    state.bootProgress = Math.min(1, state.bootProgress + dt / BOOT_SECONDS);
    if (bootStep < BOOT_MESSAGES.length && state.bootProgress >= BOOT_MESSAGES[bootStep][0]) {
      log(BOOT_MESSAGES[bootStep][1]);
      bootStep += 1;
    }
    if (state.bootProgress < 1) return;
    state.power = 'online';
    setPose('stable');
    Object.assign(state.arm, ARM_STOWED);
    log('Reboot complete: all systems online', 'ok');
  }

  function shutdown() {
    sequencer.cancel();
    state.autonomous = false;
    clearMission();
    robot.releaseLegs();
    locomotion.halt();
    setSensors({});
    state.scan.active = false;
    Object.assign(state.fault, { active: false, recovering: false, severity: 0 });
    if (state.drone.phase !== 'docked' && state.drone.phase !== 'recalling') drone.recall();
    Object.assign(state.arm, { shoulder: -10, elbow: 60, wristPitch: 0 }); // unpowered arm sags to the ground
    state.power = 'shutdown';
  }

  return {
    takeOver, setPose, shutdown,

    startMission(id) {
      const mission = missions[id];
      sequencer.cancel();
      sensors.stopScan();
      locomotion.setMode('idle');
      state.mission = { id, name: mission.name, status: 'active' };
      environment.setZone(mission.zone);
      log(`Mission started: ${mission.name}`);
      sequencer.start(mission.name, withStatus(mission));
    },
    startGrab() {
      takeOver();
      sequencer.start('Grab debris demo', grabDebris());
    },
    startClimb() {
      takeOver();
      sequencer.start('Obstacle climb', climb());
    },

    setAutonomous(enabled) {
      if (!enabled) {
        takeOver();
        return;
      }
      state.autonomous = true;
      log('Autonomous mode on', 'ok');
    },

    autoStabilize() {
      if (state.mission?.id !== 'systems') takeOver();
      robot.releaseLegs();
      locomotion.setMode('idle');
      setPose('stable');
      state.fault.recovering = true;
      log('Auto stabilize engaged: redistributing load');
    },

    reboot() {
      if (state.power === 'online') shutdown();
      state.power = 'booting';
      state.bootProgress = 0;
      bootStep = 0;
      log('Reboot started');
    },

    reset() {
      sequencer.cancel();
      environment.setZone(null);
    },

    update(dt) {
      updateBoot(dt);
      updateFault(dt);
      sequencer.update(dt);
      if (state.autonomous && !state.activity && state.power === 'online') sequencer.start('Autonomous patrol', patrol());
    },
  };
}
