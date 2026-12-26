// Wires all modules to the shared state and advances them in a fixed order.
import { createStore } from './state.js';
import { createEnvironment } from './environment.js';
import { createRobot } from './robot/robotBuilder.js';
import { createArm } from './robot/arm.js';
import { createSensors } from './robot/sensors.js';
import { createDrone } from './robot/drone.js';
import { createMissions } from './missions.js';
import { createTelemetry } from './telemetry.js';
import { createCommands } from './commands.js';

const MAX_STEP = 1 / 30;

export function createSimulation(stage) {
  const { scene } = stage;
  const store = createStore();
  const environment = createEnvironment(scene);
  const robot = createRobot(scene, store, environment);
  const arm = createArm(scene, store.state, environment, robot);
  const sensors = createSensors(scene, store, environment, robot);
  const drone = createDrone(scene, store, robot, [arm.tip, sensors.mastCamera]);
  const missions = createMissions(store, { environment, robot, arm, sensors, drone });
  const telemetry = createTelemetry(store, environment);
  const parts = { stage, environment, robot, arm, sensors, drone, telemetry, missions };
  const commands = createCommands(store, { ...parts, step });
  commands.resetSimulation();

  function step(dt) {
    store.state.time += dt;
    missions.update(dt);
    robot.update(dt);
    arm.update(dt);
    sensors.update(dt);
    drone.update(dt);
    environment.update(dt, store.state);
    telemetry.update(dt);
  }

  return {
    ...parts, state: store.state, commands,

    // Splits long frames into small steps, so slow devices stay in real time.
    advance(seconds) {
      const steps = Math.ceil(seconds / MAX_STEP);
      for (let i = 0; i < steps; i += 1) step(seconds / steps);
    },
    applyTheme(theme) {
      stage.applyTheme(theme);
      environment.applyTheme(theme);
      sensors.applyTheme(theme);
    },
  };
}
