// Assembles the robot hierarchy and solves body pose and legs every frame.
import * as THREE from 'three';
import { FAULT_LEG, LEG_IDS, LIMITS } from '../state.js';
import { approach, clamp, degToRad, easeInOut, radToDeg } from './kinematics.js';
import { createLeg, LEG } from './leg.js';
import { createLocomotion } from './locomotion.js';
import { box, createMaterials, cylinder, glowTexture, group, labelTexture, mesh } from './materials.js';

// Lowest points of hull and hips in the body frame, for one side and end (the robot is symmetric).
const UNDERSIDE = [[0.33, -0.14, 0.68], [0.55, -0.08, 0], [0.47, -0.08, 0.56]];
const REST_HEIGHT = 0.18; // belly on the ground after a shutdown
const LEAN = 0.4; // share of a tilt that shifts the body sideways, keeps the feet under the hips
const MANUAL_JOINTS = ['hip', 'lift', 'knee', 'ankle'];
const HOVER = 0.03; // a leg under manual control carries no load and stays off the floor
const RELEASE_SECONDS = 0.6;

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
  const floors = {}; // lowest allowed height of each foot that is not planted
  const tiltRotation = new THREE.Quaternion();
  const tiltInverse = new THREE.Quaternion();
  const upInBody = new THREE.Vector3();
  const toBody = new THREE.Matrix4();
  const point = new THREE.Vector3();
  const lean = new THREE.Vector3();
  const stride = new THREE.Vector3();
  const solved = {};

  // Interlocks: the hull stays off the ground and every foot stays within reach.
  let ceiling = Infinity;
  function heightLimits(dt) {
    const { x: sideY, y: upY, z: frontY } = upInBody;
    const drop = Math.max(...UNDERSIDE.map(([x, y, z]) => Math.abs(sideY) * x - upY * y + Math.abs(frontY) * z));
    const reach = LEG.femur + LEG.tibia - 0.08;
    const above = (y, distance) => {
      const horizontal = Math.max(0, distance - LEG.coxa * 0.7);
      return y + LEG.foot - point.y + Math.sqrt(Math.max(0.01, reach ** 2 - horizontal ** 2));
    };
    let max = Infinity; // for the feet where they are now
    let steady = Infinity; // for both ends of the stride, so the hull does not bob with every step
    const sin = Math.sin(state.pose.heading), cos = Math.cos(state.pose.heading);
    for (const foot of locomotion.feet) {
      if (state.legs[foot.id].manual) continue;
      point.copy(legs[foot.id].root.position).applyQuaternion(tiltRotation);
      point.x += lean.x;
      point.z += lean.z;
      const x = state.pose.x + cos * point.x + sin * point.z;
      const z = state.pose.z - sin * point.x + cos * point.z;
      max = Math.min(max, above(foot.pos.y, Math.hypot(foot.pos.x - x, foot.pos.z - z)));
      locomotion.strideOf(foot, stride);
      const dx = foot.home.x - point.x, dz = foot.home.z - point.z;
      const ground = foot.swinging ? Math.min(foot.from.y, foot.aim.y) : foot.pos.y;
      steady = Math.min(steady, above(ground, Math.max(Math.hypot(dx + stride.x, dz + stride.z), Math.hypot(dx - stride.x, dz - stride.z))));
    }
    ceiling = Math.min(max, clamp(steady, Math.min(ceiling, bodyY) - dt, ceiling + dt * 0.4));
    const min = Math.min(locomotion.support.y + 0.03 + drop, max, bodyY + dt * 1.5);
    return { min, max: Math.max(min, ceiling) };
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
    upInBody.set(0, 1, 0).applyQuaternion(tiltInverse.copy(tiltRotation).invert());
    lean.set(0, 1, 0).applyQuaternion(tiltRotation).multiplyScalar((bodyY - support.y) * LEAN);
    const limits = heightLimits(dt);
    bodyY = clamp(support.y + height + wobble(6.7, 11) * 0.008, limits.min, limits.max);
    state.pose.height = bodyY - support.y;

    root.position.set(state.pose.x, 0, state.pose.z);
    root.rotation.y = state.pose.heading;
    body.position.set(lean.x, bodyY, lean.z);
    root.updateWorldMatrix(false, false);
    body.updateWorldMatrix(false, false);
    toBody.copy(body.matrixWorld).invert();
  }

  function updateLeg(leg, foot, dt) {
    const status = state.legs[leg.id];
    const { angles } = leg;
    const swing = locomotion.swingOf(foot);
    let raised = false;

    if (status.manual) {
      for (const joint of MANUAL_JOINTS) {
        angles[joint] = approach(angles[joint], degToRad(status.manual[joint]), 9, 3.2, dt);
      }
      leg.joints[2].getWorldPosition(point);
      floors[leg.id] = approach(floors[leg.id], environment.softHeightAt(point.x, point.z) + HOVER, 8, 1, dt);
      leg.clearGround(angles, upInBody, bodyY, floors[leg.id]);
      raised = true;
    } else {
      const release = releases[leg.id];
      let hover = 0;
      if (release) { // set the foot down from above instead of dragging it along the floor
        release.t = Math.min(1, release.t + dt / RELEASE_SECONDS);
        hover = HOVER * Math.sin(Math.PI * easeInOut(release.t));
      }
      point.copy(foot.pos);
      point.y += LEG.foot + hover;
      leg.solve(point.applyMatrix4(toBody), upInBody, solved);
      if (release) {
        const s = easeInOut(clamp((release.t - 0.15) / 0.65, 0, 1)); // up, across, then straight down
        for (const joint of MANUAL_JOINTS) solved[joint] = release.from[joint] + (solved[joint] - release.from[joint]) * s;
        floors[leg.id] = release.floor + (foot.pos.y - release.floor) * s + hover;
        if (release.t < 1) leg.clearGround(solved, upInBody, bodyY, floors[leg.id]);
        else delete releases[leg.id];
      }
      if (leg.id === FAULT_LEG && swing !== null) { // the faulty leg twitches in the air, planted feet stay put
        const twitch = state.fault.severity * Math.sin(Math.PI * swing) ** 2;
        solved.knee += twitch * 0.05 * Math.sin(state.time * 23);
        solved.hip += twitch * 0.04 * Math.sin(state.time * 17);
      }
      Object.assign(angles, solved);
    }
    leg.apply();

    for (const joint of MANUAL_JOINTS) status.angles[joint] = radToDeg(angles[joint]);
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

  function floorOf(id) {
    const planted = !state.legs[id].manual && !releases[id];
    return planted ? locomotion.feet.find((f) => f.id === id).pos.y : floors[id];
  }

  // Ends manual control of a leg: the foot blends down to a planted position.
  function release(id, x, z) {
    const floor = floorOf(id);
    locomotion.plant(id, x, z);
    releases[id] = { t: 0, from: { ...legs[id].angles }, floor };
    state.legs[id].manual = null;
  }

  // Starts manual control of a leg from its live pose, so nothing jumps.
  function takeLeg(id) {
    const leg = state.legs[id];
    if (leg.manual) return leg.manual;
    floors[id] = floorOf(id);
    delete releases[id];
    return (leg.manual = { ...leg.angles });
  }

  function resetLeg(id) {
    const home = locomotion.homeOf(id);
    release(id, home.x, home.z);
  }

  return {
    root, body, legs, materials, locomotion, addDebugFrame,
    toBody, upInBody, // live transforms, refreshed by update()

    // A leg may leave the ground only if at least three other feet stand around the robot center.
    canLift(id) {
      if (state.legs[id].manual) return true;
      const [x, , z] = body.matrixWorld.elements.slice(12);
      const bearings = locomotion.feet
        .filter((f) => f.id !== id && !state.legs[f.id].manual && !releases[f.id])
        .map((f) => Math.atan2(f.pos.x - x, f.pos.z - z)).sort((a, b) => a - b);
      const widestGap = Math.max(...bearings.map((b, i) => (bearings[i + 1] ?? bearings[0] + 2 * Math.PI) - b));
      return bearings.length >= 3 && widestGap < degToRad(170);
    },

    setJoint(id, joint, degrees) {
      takeLeg(id)[joint] = degrees;
    },

    liftFoot(id) {
      const leg = legs[id];
      leg.joints[2].getWorldPosition(point);
      point.y = environment.heightAt(point.x, point.z) + LEG.foot + 0.34;
      leg.solve(point.applyMatrix4(toBody), upInBody, solved);
      Object.assign(takeLeg(id), {
        lift: radToDeg(solved.lift),
        ...Object.fromEntries(['hip', 'knee', 'ankle'].map((j) => [j, clamp(radToDeg(solved[j]), ...LIMITS[j])])),
      });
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

    // True once all legs stand and the body has reached its commanded tilt.
    settled: () => locomotion.standing() && Object.keys(releases).length === 0
      && Math.abs(tilt.pitch - degToRad(state.body.pitch) - locomotion.support.pitch) < 0.02
      && Math.abs(tilt.roll - degToRad(state.body.roll) - locomotion.support.roll) < 0.02,

    releaseLegs() {
      for (const id of LEG_IDS) if (state.legs[id].manual) resetLeg(id);
    },

    reset() {
      for (const id of LEG_IDS) delete releases[id];
      tilt.pitch = tilt.roll = 0;
      height = state.body.height;
      ceiling = Infinity;
      locomotion.reset();
    },

    update(dt) {
      locomotion.update(dt, Object.keys(releases).length === 0);
      updateBody(dt);
      locomotion.feet.forEach((foot) => updateLeg(legs[foot.id], foot, dt));
      updateLights();
      updateView();
    },
  };
}
