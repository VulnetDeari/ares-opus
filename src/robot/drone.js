// Scout drone: docked > launching > hovering > orbiting > recalling > docked
import * as THREE from 'three';
import { approach } from './kinematics.js';
import { box, cylinder, glowTexture, group, mesh } from './materials.js';

const HOVER_SECONDS = 1.6;
const ORBIT_SPEED = 1.5; // m/s along the orbit

export function createDrone(scene, store, robot) {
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
  const euler = new THREE.Euler(0, 0, 0, 'YXZ');
  const lookTarget = new THREE.Vector3();
  let orbitAngle = 0;
  let hoverTime = 0;
  let rotorSpeed = 0;
  let yaw = 0;

  function setPhase(phase, message, level) {
    state.drone.phase = phase;
    if (message) log(message, level);
  }

  function flyTo(x, y, z, dt) {
    position.x = approach(position.x, x, 2.4, 2.4, dt);
    position.y = approach(position.y, y, 2.6, 1.2, dt);
    position.z = approach(position.z, z, 2.4, 2.4, dt);
  }

  // Wide orbits and orbits next to structures fly above the tunnel portal.
  function cruiseAltitude() {
    const { x, z } = state.pose;
    return Math.hypot(x, z) > 2 || state.drone.radius > 3.2 ? 3.15 : 1.75;
  }

  function placeInDock() {
    position.copy(dock);
    scoutDrone.quaternion.copy(dockRotation);
  }

  return {
    droneDock, scoutDrone, camera,

    launch() {
      yaw = state.pose.heading;
      setPhase('launching', 'Drone launched', 'ok');
    },
    recall() {
      setPhase('recalling', 'Drone recalled: returning to dock');
    },
    reset() {
      rotorSpeed = 0;
    },

    update(dt) {
      const { drone, pose } = state;
      droneDock.updateWorldMatrix(true, false);
      droneDock.matrixWorld.decompose(dock, dockRotation, lookTarget);
      dock.y += 0.01;
      const altitude = cruiseAltitude();

      switch (drone.phase) {
        case 'docked':
          placeInDock();
          break;
        case 'launching':
          flyTo(dock.x, altitude, dock.z, dt);
          if (altitude - position.y < 0.08) {
            hoverTime = 0;
            setPhase('hovering');
          }
          break;
        case 'hovering':
          flyTo(dock.x, altitude + Math.sin(hoverTime * 4) * 0.05, dock.z, dt);
          hoverTime += dt;
          if (hoverTime > HOVER_SECONDS) {
            orbitAngle = pose.heading + Math.PI;
            setPhase('orbiting', `Drone orbit established: radius ${drone.radius.toFixed(1)} m`);
          }
          break;
        case 'orbiting': {
          orbitAngle += (ORBIT_SPEED / drone.radius) * dt;
          const x = pose.x + Math.sin(orbitAngle) * drone.radius;
          const z = pose.z + Math.cos(orbitAngle) * drone.radius;
          flyTo(x, altitude + Math.sin(state.time * 1.3) * 0.08, z, dt);
          yaw = orbitAngle + Math.PI / 2;
          break;
        }
        case 'recalling': {
          const offset = Math.hypot(position.x - dock.x, position.z - dock.z);
          flyTo(dock.x, offset < 0.05 ? dock.y : Math.max(position.y, dock.y + 1), dock.z, dt);
          yaw = approach(yaw, pose.heading + Math.round((yaw - pose.heading) / (2 * Math.PI)) * 2 * Math.PI, 3, 3, dt);
          if (position.y - dock.y < 0.012) {
            placeInDock();
            setPhase('docked', 'Drone docked', 'ok');
          }
          break;
        }
      }

      const airborne = drone.phase !== 'docked';
      if (airborne) {
        euler.set(drone.phase === 'orbiting' ? 0.1 : 0, yaw, drone.phase === 'orbiting' ? 0.12 : 0);
        scoutDrone.quaternion.slerp(flightRotation.setFromEuler(euler), 1 - Math.exp(-4 * dt));
      }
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
