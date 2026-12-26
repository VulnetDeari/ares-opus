// Assembles the robot hierarchy and solves body pose and legs every frame.
import * as THREE from 'three';
import { FAULT_LEG, LEG_IDS, LIMITS } from '../state.js';
import { approach, clamp, degToRad, easeInOut, radToDeg } from './kinematics.js';
import { createLeg, LEG } from './leg.js';
import { createLocomotion } from './locomotion.js';
import { box, createMaterials, cylinder, glowTexture, group, labelTexture, mesh } from './materials.js';

const HULL = { halfLength: 0.68, halfWidth: 0.33, halfHeight: 0.14 };
const REST_HEIGHT = 0.18; // belly on the ground after a shutdown
const LEAN = 0.4; // share of a tilt that shifts the body sideways, keeps the feet under the hips
const MANUAL_JOINTS = ['hip', 'lift', 'knee', 'ankle'];

function buildChassis(m) {
  const body = group('body');
  body.add(
    box(0.62, 0.17, 1.18, m.armorDark, 0, -0.045, 0, 0.05),
    box(0.54, 0.1, 1.0, m.armor, 0, 0.075, 0.01, 0.035),
    box(0.34, 0.035, 0.36, m.armorDark, 0, 0.135, -0.24, 0.012),
    // Front bumper with emergency marking
    box(0.5, 0.13, 0.1, m.armor, 0, -0.03, 0.62, 0.03),
    box(0.4, 0.05, 0.012, m.hazard, 0, -0.045, 0.674, 0.003),
    // Rear power unit
    box(0.46, 0.2, 0.24, m.armor, 0, 0.055, -0.63, 0.035),
    box(0.3, 0.045, 0.05, m.yellow, 0, 0.175, -0.63, 0.015),
  );
  for (let i = 0; i < 6; i += 1) {
    body.add(box(0.36, 0.012, 0.02, m.armorDark, 0, -0.01 + i * 0.026, -0.755, 0.004));
  }

  const label = new THREE.MeshStandardMaterial({
    map: labelTexture('ARES OPUS', ['DISASTER', 'RESCUE']), metalness: 0.1, roughness: 0.55,
  });
  for (const side of [-1, 1]) {
    body.add(
      box(0.03, 0.05, 0.98, m.hazard, side * 0.312, -0.1, 0, 0.006),
      box(0.012, 0.014, 0.7, m.statusLed, side * 0.273, 0.1, 0.02, 0.004),
      box(0.05, 0.05, 0.2, m.statusLed, side * 0.215, 0.09, -0.655, 0.01),
      cylinderAt(0.022, 0.5, m.steel, 'z', side * 0.2, 0.135, 0.1), // cable conduit
    );
    // Name plate between the front and middle hips
    const plate = mesh(new THREE.PlaneGeometry(0.25, 0.047), label, side * 0.3165, -0.035, 0.23);
    plate.rotation.y = side * Math.PI / 2;
    body.add(plate);
    for (const z of [-0.46, 0, 0.46]) body.add(box(0.16, 0.13, 0.2, m.armor, side * 0.31, -0.005, z, 0.03));
  }
  const deckLabel = mesh(new THREE.PlaneGeometry(0.36, 0.068).rotateX(-Math.PI / 2), label, 0, 0.127, 0.2);
  deckLabel.rotation.y = Math.PI;
  body.add(deckLabel);

  // Warning beacon
  const beaconMaterial = new THREE.MeshStandardMaterial({
    color: '#5a1410', roughness: 0.3, emissive: '#ff2a1a', emissiveIntensity: 0,
  });
  const beacon = cylinder(0.035, 0.05, beaconMaterial, 'y', 20, 0.028);
  beacon.position.set(0.17, 0.2, -0.6);
  const beaconLight = new THREE.PointLight('#ff3a24', 0, 5, 1.8);
  beaconLight.position.set(0.17, 0.42, -0.6);
  body.add(beacon, beaconLight);
  return { body, setBeacon(level) {
    beaconMaterial.emissiveIntensity = level * 5;
    beaconLight.intensity = level * 3.5;
  } };
}

function cylinderAt(radius, length, material, axis, x, y, z) {
  const object = cylinder(radius, length, material, axis);
  object.position.set(x, y, z);
  return object;
}

export function createRobot(scene, store, environment) {
  const { state } = store;
  const materials = createMaterials();
  const root = group('robotRoot');
  const { body, setBeacon } = buildChassis(materials);
  root.add(body);
  scene.add(root);

  const legs = Object.fromEntries(LEG_IDS.map((id) => [id, createLeg(id, materials)]));
  for (const leg of Object.values(legs)) body.add(leg.root);
  const locomotion = createLocomotion(state, legs, environment);

  const faultGlow = new THREE.Sprite(new THREE.SpriteMaterial({
    map: glowTexture(), color: '#ff2d1c', transparent: true, depthTest: false, depthWrite: false, opacity: 0,
  }));
  faultGlow.scale.setScalar(0.75);
  legs[FAULT_LEG].joints[1].add(faultGlow);

  const debugFrames = [];
  for (const object of [body, ...Object.values(legs).flatMap((leg) => leg.joints)]) addDebugFrame(object);
  function addDebugFrame(object) {
    const axes = new THREE.AxesHelper(object === body ? 0.5 : 0.2);
    axes.material.depthTest = false;
    axes.renderOrder = 10;
    axes.visible = false;
    object.add(axes);
    debugFrames.push(axes);
  }

  const tilt = { pitch: 0, roll: 0 };
  const releases = {}; // running blends from manual control back to inverse kinematics
  const tiltRotation = new THREE.Quaternion();
  const upInBody = new THREE.Vector3();
  const toBody = new THREE.Matrix4();
  const point = new THREE.Vector3();
  const lean = new THREE.Vector3();
  const solved = {};

  // Interlocks: the hull stays off the ground and every planted foot stays within reach.
  function heightLimits() {
    const { pitch, roll } = tilt;
    const min = locomotion.support.y + 0.03 + HULL.halfHeight * Math.cos(pitch) * Math.cos(roll)
      + HULL.halfLength * Math.abs(Math.sin(pitch)) * Math.cos(roll)
      + HULL.halfWidth * Math.abs(Math.sin(roll)) * Math.cos(pitch);
    let max = Infinity;
    const reach = LEG.femur + LEG.tibia - 0.08;
    const sin = Math.sin(state.pose.heading), cos = Math.cos(state.pose.heading);
    for (const foot of locomotion.feet) {
      if (state.legs[foot.id].manual) continue;
      point.copy(legs[foot.id].root.position).applyQuaternion(tiltRotation);
      point.x += lean.x;
      point.z += lean.z;
      const x = state.pose.x + cos * point.x + sin * point.z;
      const z = state.pose.z - sin * point.x + cos * point.z;
      const horizontal = Math.max(0, Math.hypot(foot.pos.x - x, foot.pos.z - z) - LEG.coxa * 0.7);
      max = Math.min(max, foot.pos.y + LEG.foot - point.y + Math.sqrt(Math.max(0.01, reach ** 2 - horizontal ** 2)));
    }
    return { min: Math.min(min, max), max };
  }

  let height = state.body.height;
  let bodyY = height;

  function updateBody(dt) {
    const off = state.power === 'shutdown';
    const { support } = locomotion;
    const shake = state.fault.severity;
    const t = state.time;
    const wobble = (a, b) => shake * (Math.sin(t * a) + 0.6 * Math.sin(t * b + 1.3));
    const target = off ? REST_HEIGHT : state.body.height;

    tilt.pitch = approach(tilt.pitch, off ? 0 : degToRad(state.body.pitch) + support.pitch, 6, 1.2, dt);
    tilt.roll = approach(tilt.roll, off ? 0 : degToRad(state.body.roll) + support.roll, 6, 1.2, dt);
    height = approach(height, target, 5, 0.7, dt);

    body.rotation.set(-tilt.pitch - wobble(5.1, 9.7) * 0.022, 0, tilt.roll + wobble(4.3, 8.3) * 0.034);
    tiltRotation.setFromEuler(body.rotation);
    lean.set(0, 1, 0).applyQuaternion(tiltRotation).multiplyScalar((bodyY - support.y) * LEAN);
    const limits = heightLimits();
    bodyY = clamp(support.y + height + wobble(6.7, 11) * 0.008, limits.min, limits.max);
    state.pose.height = bodyY - support.y;

    root.position.set(state.pose.x, 0, state.pose.z);
    root.rotation.y = state.pose.heading;
    body.position.set(lean.x, bodyY, lean.z);
    root.updateWorldMatrix(false, false);
    body.updateWorldMatrix(false, false);
    toBody.copy(body.matrixWorld).invert();
    upInBody.set(0, 1, 0).applyQuaternion(tiltRotation.invert());
  }

  function updateLeg(leg, foot, dt) {
    const status = state.legs[leg.id];
    const { angles } = leg;
    let raised = false;

    if (status.manual) {
      for (const joint of MANUAL_JOINTS) {
        angles[joint] = approach(angles[joint], degToRad(status.manual[joint]), 9, 3.2, dt);
      }
      const groundY = environment.heightAt(foot.pos.x, foot.pos.z);
      leg.clearGround(angles, upInBody, bodyY, groundY);
      raised = leg.foot.getWorldPosition(point).y - LEG.foot > groundY + 0.04;
    } else {
      point.copy(foot.pos);
      point.y += LEG.foot;
      leg.solve(point.applyMatrix4(toBody), upInBody, solved);
      const release = releases[leg.id];
      if (release) {
        release.t = Math.min(1, release.t + dt / 0.6);
        const s = easeInOut(release.t);
        for (const joint of MANUAL_JOINTS) solved[joint] = release.from[joint] + (solved[joint] - release.from[joint]) * s;
        if (release.t === 1) delete releases[leg.id];
      }
      if (leg.id === FAULT_LEG && state.fault.severity > 0) {
        solved.knee += state.fault.severity * 0.05 * Math.sin(state.time * 23);
        solved.hip += state.fault.severity * 0.04 * Math.sin(state.time * 17);
      }
      Object.assign(angles, solved);
    }
    leg.apply();

    for (const joint of MANUAL_JOINTS) status.angles[joint] = radToDeg(angles[joint]);
    const swing = locomotion.swingOf(foot);
    if (state.power !== 'online') status.status = 'idle';
    else if (state.fault.active && leg.id === FAULT_LEG) status.status = 'error';
    else if (raised) status.status = 'lifting';
    else if (releases[leg.id]) status.status = 'moving';
    else if (swing === null) status.status = 'grounded';
    else status.status = swing < 0.4 ? 'lifting' : 'moving';
  }

  function updateLights() {
    const { statusLed, faultLed, lampLed } = materials;
    const blink = Math.sin(state.time * 10) > 0 ? 1 : 0; // about 1.6 flashes per second
    const online = state.power === 'online';
    const faulty = state.fault.severity > 0;
    statusLed.emissive.set(faulty ? '#ff8a1f' : state.power === 'booting' ? '#ffb52e' : state.autonomous ? '#4f9dff' : '#8fe9ff');
    if (online) statusLed.emissiveIntensity = faulty ? 0.5 + blink * 2.5 : 2.2;
    else statusLed.emissiveIntensity = state.power === 'booting' ? 1 + Math.sin(state.time * 6) : 0;
    faultLed.emissive.set(faulty ? '#ff2a1a' : statusLed.emissive);
    faultLed.emissiveIntensity = faulty ? blink * 6 : statusLed.emissiveIntensity;
    faultGlow.material.opacity = faulty ? 0.35 + blink * 0.6 : 0;
    lampLed.emissive.set('#fff2cf');
    lampLed.emissiveIntensity = online && state.sensors.searchLight ? 5 : 0;
    setBeacon(faulty ? blink * Math.min(1, state.fault.severity * 1.5) : 0);
  }

  // Debug views touch many objects, so they are applied only when a switch has changed.
  const shown = { wireframe: false, debugFrames: false };
  function updateView() {
    const { wireframe, debugFrames: frames } = state.view;
    if (wireframe !== shown.wireframe) materials.setWireframe(wireframe);
    if (frames !== shown.debugFrames) for (const axes of debugFrames) axes.visible = frames;
    Object.assign(shown, { wireframe, debugFrames: frames });
  }

  // Ends manual control of a leg: the foot blends down to a planted position.
  function release(id, x, z) {
    locomotion.plant(id, x, z);
    releases[id] = { t: 0, from: { ...legs[id].angles } };
    state.legs[id].manual = null;
  }

  function resetLeg(id) {
    const home = locomotion.homeOf(id);
    release(id, home.x, home.z);
  }

  return {
    root, body, legs, materials, locomotion, addDebugFrame,
    toBody, upInBody, // live transforms, refreshed by update()

    setJoint(id, joint, degrees) {
      const leg = state.legs[id];
      delete releases[id];
      leg.manual ??= { ...leg.angles }; // start from the live pose, so nothing jumps
      leg.manual[joint] = degrees;
    },

    liftFoot(id) {
      const leg = legs[id];
      leg.joints[2].getWorldPosition(point);
      point.y = environment.heightAt(point.x, point.z) + LEG.foot + 0.34;
      leg.solve(point.applyMatrix4(toBody), upInBody, solved);
      delete releases[id];
      state.legs[id].manual = {
        lift: radToDeg(solved.lift),
        ...Object.fromEntries(['hip', 'knee', 'ankle'].map((j) => [j, clamp(radToDeg(solved[j]), ...LIMITS[j])])),
      };
    },

    // Lowers the foot straight down from where it is, limited to a safe stance distance.
    plantFoot(id) {
      const hip = legs[id].root.getWorldPosition(new THREE.Vector3());
      legs[id].joints[2].getWorldPosition(point);
      const dx = point.x - hip.x, dz = point.z - hip.z;
      const distance = Math.hypot(dx, dz);
      const scale = clamp(distance, 0.45, 0.95) / distance;
      release(id, hip.x + dx * scale, hip.z + dz * scale);
    },

    resetLeg,
    releaseLegs() {
      for (const id of LEG_IDS) if (state.legs[id].manual) resetLeg(id);
    },

    reset() {
      for (const id of LEG_IDS) delete releases[id];
      tilt.pitch = tilt.roll = 0;
      height = state.body.height;
      locomotion.reset();
    },

    update(dt) {
      locomotion.update(dt);
      updateBody(dt);
      locomotion.feet.forEach((foot) => updateLeg(legs[foot.id], foot, dt));
      updateLights();
      updateView();
    },
  };
}
