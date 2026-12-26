// Scout drone: docked > launching > hovering > orbiting > recalling > docked
import * as THREE from 'three';
import { angleDelta, approach, clamp, easeInOut } from './kinematics.js';
import { box, cylinder, glowTexture, group, mesh } from './materials.js';

const HOVER_SECONDS = 1.6;
const ORBIT_SPEED = 1.5; // m/s along the orbit
const FLIGHT_SPEED = 2.4;
const SPRING = 2.6; // 1/s, how fast a new target is joined
const LOW_ALTITUDE = 1.75;
const HIGH_ALTITUDE = 3.15; // clears the tunnel portal and the racks
// Start and landing lane in the dock frame. It leans away from the mast, whatever the tilt of the robot is.
const LANE = new THREE.Vector3(0, Math.cos(0.2), -Math.sin(0.2));

// `tips`: outermost points of the robot that the drone has to stay clear of.
export function createDrone(scene, store, robot, tips) {
  const { state, log } = store;
  const m = robot.materials;

  const droneDock = group('droneDock');
  droneDock.position.set(0.02, 0.155, -0.24);
  for (const x of [-0.12, 0.12]) droneDock.add(box(0.03, 0.02, 0.3, m.yellow, x, 0.005, 0, 0.005));
  droneDock.add(box(0.2, 0.012, 0.05, m.hazardShort, 0, 0.002, 0.16, 0.003));
  robot.body.add(droneDock);

  const scoutDrone = group('scoutDrone');
  const navLight = (color) => new THREE.MeshStandardMaterial({ color: '#111111', emissive: color, emissiveIntensity: 3 });
  const port = navLight('#ff3b2f'), starboard = navLight('#3dff8b');
  scoutDrone.add(box(0.12, 0.05, 0.17, m.armor, 0, 0.045, 0, 0.02), box(0.07, 0.014, 0.1, m.yellow, 0, 0.074, 0, 0.005));
  const gimbal = mesh(new THREE.SphereGeometry(0.024, 16, 12), m.glass, 0, 0.022, 0.085);
  scoutDrone.add(gimbal);
  const rotors = [];
  const bladeMaterial = new THREE.MeshStandardMaterial({ color: '#c9d2d8', transparent: true, opacity: 0.32, side: THREE.DoubleSide, depthWrite: false });
  for (const [x, z] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const arm = cylinder(0.009, 0.15, m.armor, 'x', 10);
    arm.position.set(x * 0.085, 0.05, z * 0.085);
    arm.rotation.y = -Math.atan2(z, x);
    const guard = mesh(new THREE.TorusGeometry(0.078, 0.006, 8, 32).rotateX(Math.PI / 2), m.yellow, x * 0.145, 0.066, z * 0.145);
    const motor = cylinder(0.016, 0.03, m.steel, 'y', 12);
    motor.position.set(x * 0.145, 0.055, z * 0.145);
    const rotor = group('rotor',
      mesh(new THREE.CircleGeometry(0.07, 24).rotateX(-Math.PI / 2), bladeMaterial),
      box(0.138, 0.003, 0.014, m.steel, 0, 0, 0, 0.001));
    rotor.position.set(x * 0.145, 0.074, z * 0.145);
    rotor.children[0].castShadow = false;
    rotors.push(rotor);
    scoutDrone.add(arm, guard, motor, rotor,
      mesh(new THREE.SphereGeometry(0.008, 8, 6), x > 0 ? port : starboard, x * 0.145, 0.035, z * 0.145));
  }
  const beacon = new THREE.Sprite(new THREE.SpriteMaterial({
    map: glowTexture(), color: '#8fe9ff', transparent: true, depthWrite: false, opacity: 0,
  }));
  beacon.position.y = 0.01;
  beacon.scale.setScalar(0.34);
  scoutDrone.add(beacon);
  scoutDrone.scale.setScalar(1.25);
  scene.add(scoutDrone);

  const camera = new THREE.PerspectiveCamera(62, 16 / 10, 0.05, 60);
  const { position } = scoutDrone;
  const dock = new THREE.Vector3();
  const dockRotation = new THREE.Quaternion();
  const flightRotation = new THREE.Quaternion();
  const attitude = new THREE.Quaternion(); // smoothed flight attitude
  const euler = new THREE.Euler(0, 0, 0, 'YXZ');
  const lookTarget = new THREE.Vector3();
  const lane = new THREE.Vector3(); // lane direction in the world
  const side = new THREE.Vector3();
  const before = { dock: new THREE.Vector3(), lane: new THREE.Vector3(), x: 0, z: 0 }; // robot pose one step earlier
  const velocity = new THREE.Vector3();
  const target = new THREE.Vector3();
  const feed = new THREE.Vector3(); // velocity of the target
  const slack = new THREE.Vector3(); // remaining distance to the target and its speed
  const slackSpeed = new THREE.Vector3();
  const point = new THREE.Vector3();
  let along = 0; // distance from the dock on the lane
  let inLane = true;
  let route = ''; // what the drone currently follows
  let joined = '';
  let orbitAngle = 0;
  let orbitRadius = 0;
  let altitude = 0;
  let hoverTime = 0;
  let rotorSpeed = 0;
  let yaw = 0;

  function setPhase(phase, message, level) {
    state.drone.phase = phase;
    if (message) log(message, level);
  }

  // Follows `target`, which itself moves with the velocity `feed`. Only the distance to it is damped,
  // so the drone does not trail behind a walking robot. A new target is joined at the current speed.
  function steer(dt) {
    if (route !== joined) {
      slack.subVectors(position, target);
      slackSpeed.subVectors(velocity, feed);
      joined = route;
    }
    slackSpeed.addScaledVector(slack, -(SPRING ** 2) * dt).multiplyScalar(1 / (1 + 2 * SPRING * dt));
    slack.addScaledVector(slackSpeed, dt);
    position.addVectors(target, slack);
    velocity.addVectors(feed, slackSpeed);
  }

  // Aims at the lane point `along` meters from the dock. The lane moves and tilts with the robot.
  function aimAtLane(climbSpeed, dt) {
    route = `lane ${state.drone.phase}`;
    target.copy(dock).addScaledVector(lane, along);
    feed.copy(target).sub(before.dock).addScaledVector(before.lane, -along).divideScalar(dt)
      .addScaledVector(lane, climbSpeed);
  }

  function aimAtOrbit(angularSpeed, dt) {
    route = `orbit ${state.drone.phase}`;
    const sin = Math.sin(orbitAngle), cos = Math.cos(orbitAngle);
    target.set(state.pose.x + sin * orbitRadius, altitude, state.pose.z + cos * orbitRadius);
    feed.set((state.pose.x - before.x) / dt + cos * orbitRadius * angularSpeed, 0,
      (state.pose.z - before.z) / dt - sin * orbitRadius * angularSpeed);
  }

  // The closer the orbit gets to portal and racks, the higher it is. The same holds for the tips of
  // arm and mast, if they lean out far enough to cross the orbit.
  function wantedAltitude() {
    const { pose, drone } = state;
    const radius = Math.max(orbitRadius, drone.radius);
    const between = (from, to, share) => from + (to - from) * clamp(share, 0, 1);
    let height = between(LOW_ALTITUDE, HIGH_ALTITUDE, (Math.hypot(pose.x, pose.z) + radius - 2.5) / 1.2);
    for (const tip of tips) {
      tip.getWorldPosition(point);
      const out = Math.hypot(point.x - pose.x, point.z - pose.z);
      height = Math.max(height, between(LOW_ALTITUDE, point.y + 0.45, out - radius + 1.6));
    }
    return height;
  }

  function climbLane(dt) {
    const last = along;
    along = approach(along, (altitude - dock.y) / lane.y, 2.4, Math.min(1.3, along * 3 + 0.2), dt);
    aimAtLane((along - last) / dt, dt);
  }

  // Comes down the lane, but only while the drone is close to it.
  function sinkInLane(dt) {
    const last = along;
    if (slack.length() < 0.25) along = Math.max(0, along - Math.min(1.1, along * 2.5 + 0.08) * dt);
    aimAtLane((along - last) / dt, dt);
  }

  function fly(dt) {
    const { drone, pose } = state;
    altitude = approach(altitude, wantedAltitude(), 3, 2, dt);
    switch (drone.phase) {
      case 'launching':
        climbLane(dt);
        if (altitude - position.y < 0.08) {
          hoverTime = 0;
          setPhase('hovering');
        }
        break;
      case 'hovering':
        climbLane(dt);
        target.y += Math.sin(hoverTime * 4) * 0.05;
        hoverTime += dt;
        if (hoverTime > HOVER_SECONDS) {
          orbitAngle = pose.heading + Math.PI;
          orbitRadius = Math.hypot(position.x - pose.x, position.z - pose.z);
          setPhase('orbiting', `Drone orbit established: radius ${drone.radius.toFixed(1)} m`);
        }
        break;
      case 'orbiting': {
        const turn = ORBIT_SPEED / Math.max(orbitRadius, drone.radius);
        orbitAngle += turn * dt;
        orbitRadius = approach(orbitRadius, drone.radius, 1.5, 1, dt);
        aimAtOrbit(turn, dt);
        target.y += Math.sin(state.time * 1.3) * 0.08;
        break;
      }
      case 'recalling':
        if (inLane) sinkInLane(dt);
        else { // around the robot to its rear, clear of mast and arm
          const rest = angleDelta(orbitAngle, pose.heading + Math.PI);
          const limit = FLIGHT_SPEED / orbitRadius;
          const turn = clamp(rest * 3, -limit, limit);
          orbitAngle += turn * dt;
          aimAtOrbit(turn, dt);
          along = (altitude - dock.y) / lane.y;
          inLane = Math.abs(rest) < 0.15;
        }
        if (along === 0 && slack.length() < 0.015) setPhase('docked', 'Drone docked', 'ok');
        break;
    }
    steer(dt);

    const orbiting = drone.phase === 'orbiting';
    const course = orbiting ? orbitAngle + Math.PI / 2 : pose.heading;
    yaw = approach(yaw, yaw + angleDelta(yaw, course), 4, 3, dt);
    euler.set(orbiting ? 0.1 : 0, yaw, orbiting ? 0.12 : 0);
    attitude.slerp(flightRotation.setFromEuler(euler), 1 - Math.exp(-4 * dt));
    // Near the deck the drone takes over the tilt of the dock.
    const deck = orbiting || !inLane ? 0 : 1 - easeInOut(clamp((along - 0.05) / 0.5, 0, 1));
    scoutDrone.quaternion.slerpQuaternions(attitude, dockRotation, deck);
  }

  return {
    droneDock, scoutDrone, camera,

    launch() {
      yaw = state.pose.heading;
      attitude.copy(dockRotation);
      orbitRadius = 0;
      altitude = wantedAltitude();
      setPhase('launching', 'Drone launched', 'ok');
    },
    recall() {
      inLane = state.drone.phase !== 'orbiting';
      setPhase('recalling', 'Drone recalled: returning to dock');
    },
    reset() {
      rotorSpeed = 0;
    },

    update(dt) {
      const { drone, pose } = state;
      droneDock.updateWorldMatrix(true, false);
      droneDock.matrixWorld.decompose(dock, dockRotation, lookTarget);
      lane.copy(LANE).applyQuaternion(dockRotation);
      side.set(Math.cos(pose.heading), 0, -Math.sin(pose.heading));
      lane.addScaledVector(side, -lane.dot(side)).normalize(); // never sideways into the knees of a low robot
      dock.addScaledVector(lane, 0.01);
      if (dt > 0 && drone.phase !== 'docked') fly(dt);
      else {
        position.copy(dock);
        scoutDrone.quaternion.copy(dockRotation);
        along = 0;
        joined = 'lane launching'; // lifts off without any distance to the lane
        slack.set(0, 0, 0);
        slackSpeed.set(0, 0, 0);
      }
      before.dock.copy(dock);
      before.lane.copy(lane);
      before.x = pose.x;
      before.z = pose.z;

      const airborne = drone.phase !== 'docked';
      beacon.material.opacity = airborne ? 0.75 + 0.2 * Math.sin(state.time * 5) : 0;
      rotorSpeed = approach(rotorSpeed, airborne ? 42 : 0, 3, 60, dt);
      for (const rotor of rotors) rotor.rotation.y += rotorSpeed * dt;

      // The on-board camera keeps the robot in frame.
      camera.position.copy(position);
      camera.position.y -= 0.02;
      lookTarget.set(pose.x + Math.sin(pose.heading) * 0.8, 0.3, pose.z + Math.cos(pose.heading) * 0.8);
      camera.lookAt(lookTarget);

      drone.x = position.x;
      drone.y = position.y;
      drone.z = position.z;
    },
  };
}
