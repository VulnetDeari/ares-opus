// Telemetry simulator: derives all readouts from the live robot state.
import { clamp, damp } from './robot/kinematics.js';

const HISTORY_STEP = 0.5; // seconds per timeline sample
const HISTORY_LENGTH = 180;
const DENSITY_RADIUS = 4.5;

export function createTelemetry(store, environment) {
  const { state, log } = store;
  let nextSample = 0;
  let density = 0; // refreshed with every timeline sample, not every frame
  let lowPowerReported = false;

  const follow = (key, target, rate, dt) => {
    state.telemetry[key] = damp(state.telemetry[key], target, rate, dt);
  };

  function obstacleDensity() {
    let covered = 0;
    for (const { x, z, r } of environment.obstacles) {
      if (Math.hypot(x - state.pose.x, z - state.pose.z) < DENSITY_RADIUS) covered += Math.PI * r * r;
    }
    return clamp((covered / (Math.PI * DENSITY_RADIUS ** 2)) * 100, 0, 100);
  }

  function sampleHistory(walking) {
    if (state.time < nextSample) return;
    nextSample = state.time + HISTORY_STEP;
    density = obstacleDensity();
    const { sensors, scan, arm, drone, fault } = state;
    state.history.push({
      time: state.time,
      gait: walking,
      arm: arm.moving || arm.holding,
      sensors: sensors.lidar || sensors.thermal || scan.active,
      drone: drone.phase !== 'docked',
      fault: fault.active,
    });
    if (state.history.length > HISTORY_LENGTH) state.history.shift();
  }

  return {
    reset() {
      nextSample = 0;
      lowPowerReported = false;
    },

    update(dt) {
      const { sensors, scan, arm, gait, drone, fault, telemetry, pose } = state;
      const on = state.power === 'online';
      const walking = Object.values(state.legs).some((leg) => leg.status === 'lifting' || leg.status === 'moving');
      const wave = (speed, offset = 0) => Math.sin(state.time * speed + offset);

      const load = !on ? 0 : (walking ? 0.35 + gait.speed / 200 : 0.05) + (arm.moving ? 0.2 : 0) + (arm.holding ? 0.1 : 0);
      follow('motorTemp', 27 + (on ? 14 + load * 22 : 0) + fault.severity * 52, fault.active ? 0.45 : 0.16, dt);
      follow('hydraulics', on ? 210 - load * 22 - fault.severity * 48 + wave(3.1) * (1.5 + load * 5) : 0, on ? 2.5 : 1.2, dt);
      follow('cpu', on
        ? 16 + (sensors.lidar ? 13 : 0) + (sensors.thermal ? 9 : 0) + (scan.active ? 24 : 0) + (walking ? 8 : 0)
          + (state.activity ? 7 : 0) + (state.autonomous ? 9 : 0) + (drone.phase !== 'docked' ? 6 : 0)
          + fault.severity * 10 + wave(1.9) * 2 + wave(5.3) * 1.2
        : state.power === 'booting' ? 70 : 0, 3, dt);
      const inTunnel = pose.z < -3 ? 34 : 0;
      follow('signal', on ? 97 - Math.hypot(pose.x, pose.z) * 2 - inTunnel - fault.severity * 12 + wave(0.9) * 1.5 : 0, 2, dt);
      follow('damage', 3 + fault.severity * 15, 0.8, dt);
      follow('obstacleDensity', density, 3, dt);

      const drain = on ? 0.004 + load * 0.02 + (drone.phase !== 'docked' ? 0.006 : 0) + fault.severity * 0.03 : 0;
      telemetry.power = Math.max(8, telemetry.power - drain * dt);
      if (telemetry.power < 20 && !lowPowerReported) {
        lowPowerReported = true;
        log('Warning: battery below 20 %', 'warn');
      }
      sampleHistory(walking);
    },
  };
}
