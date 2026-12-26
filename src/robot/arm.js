// Front manipulator: armRoot > shoulderJoint > elbowJoint > wristJoint > two-finger claw.
import * as THREE from 'three';
import { LIMITS } from '../state.js';
import { approach, clamp, degToRad, radToDeg, raiseToClear, solveTwoLink } from './kinematics.js';
import { box, createPiston, cylinder, group } from './materials.js';

const UPPER = 0.46;
const FORE = 0.42;
const GRIP = 0.2; // wrist to grip point
const MOUNT = new THREE.Vector3(0, 0.1, 0.7); // shoulder axis in the body frame
const HOLD_OPENING = 0.52; // claw opening that touches the debris block
const JOINTS = ['base', 'shoulder', 'elbow', 'wristPitch', 'wrist'];

export function createArm(scene, state, environment, robot) {
  const m = robot.materials;

  // Built along local +X, turned so that +X points to the robot front.
  const armRoot = group('armRoot');
  armRoot.position.set(MOUNT.x, 0, MOUNT.z);
  const turret = cylinder(0.085, 0.1, m.armorDark, 'y');
  turret.position.y = -0.015;
  armRoot.add(turret, box(0.13, 0.11, 0.05, m.armor, 0, 0.07, -0.06), box(0.13, 0.11, 0.05, m.armor, 0, 0.07, 0.06));

  const shoulderJoint = group('shoulderJoint');
  shoulderJoint.position.y = MOUNT.y;
  const elbowJoint = group('elbowJoint');
  elbowJoint.position.x = UPPER;
  const wristJoint = group('wristJoint');
  wristJoint.position.x = FORE;
  wristJoint.rotation.order = 'ZXY';

  shoulderJoint.add(
    cylinder(0.055, 0.17, m.joint, 'z'),
    box(UPPER - 0.06, 0.075, 0.07, m.yellow, UPPER / 2, 0, 0, 0.018),
    box(0.16, 0.079, 0.074, m.hazardShort, UPPER * 0.62, 0, 0, 0.006),
  );
  elbowJoint.add(
    cylinder(0.048, 0.13, m.joint, 'z'),
    box(FORE - 0.08, 0.058, 0.056, m.armor, FORE / 2, 0, 0, 0.014),
    box(0.1, 0.02, 0.06, m.yellow, FORE * 0.55, 0.034, 0, 0.004),
  );
  wristJoint.add(
    cylinder(0.034, 0.06, m.steel, 'x', 18),
    cylinder(0.048, 0.03, m.yellow, 'x', 18),
    box(0.05, 0.05, 0.12, m.armorDark, 0.045, 0, 0, 0.01),
  );
  const fingers = [-1, 1].map((side) => {
    const finger = group('finger');
    finger.position.set(0.06, 0, side * 0.035);
    const tip = box(0.075, 0.05, 0.016, m.steel, 0.125, 0, -side * 0.004, 0.005);
    tip.rotation.y = side * 0.35;
    finger.add(box(0.1, 0.036, 0.02, m.armor, 0.05, 0, 0, 0.006), tip);
    wristJoint.add(finger);
    return { finger, side };
  });
  const tip = group('clawTip');
  tip.position.x = GRIP;
  wristJoint.add(tip);

  const shoulderPiston = createPiston(m, 0.17, 0.2, 0.016);
  armRoot.add(shoulderPiston.object);
  const elbowPiston = createPiston(m, 0.17, 0.2, 0.014);
  shoulderJoint.add(elbowPiston.object);

  robot.body.add(armRoot);
  armRoot.add(shoulderJoint);
  shoulderJoint.add(elbowJoint);
  elbowJoint.add(wristJoint);
  for (const joint of [shoulderJoint, elbowJoint, wristJoint]) robot.addDebugFrame(joint);

  const angles = { base: 0, shoulder: 0, elbow: 0, wristPitch: 0, wrist: 0 };
  let claw = state.arm.claw;
  let tipMargin = 0.035; // free height below the grip point, larger while the block is in the claw
  let debrisShare = 0; // the stowed arm avoids the loose block while the robot walks over it
  const local = new THREE.Vector3();
  const tipWorld = new THREE.Vector3();
  const { debris } = environment;

  const inBody = (point) => local.copy(point).applyMatrix4(robot.toBody).sub(MOUNT);
  const settled = () => JOINTS.every((j) => Math.abs(angles[j] - degToRad(state.arm[j])) < 0.02);
  const clawTarget = () => (state.arm.holding ? Math.max(HOLD_OPENING, state.arm.claw) : state.arm.claw);

  function applyPose() {
    armRoot.rotation.y = angles.base - Math.PI / 2;
    shoulderJoint.rotation.z = angles.shoulder;
    elbowJoint.rotation.z = -angles.elbow;
    wristJoint.rotation.set(angles.wrist, 0, angles.wristPitch);
    for (const { finger, side } of fingers) finger.rotation.y = -side * claw * 0.68;

    const cs = Math.cos(angles.shoulder), ss = Math.sin(angles.shoulder);
    shoulderPiston.update(0.075, 0.0, cs * 0.24 + ss * 0.03, MOUNT.y + ss * 0.24 - cs * 0.03);
    const ce = Math.cos(angles.elbow), se = Math.sin(angles.elbow);
    elbowPiston.update(0.12, 0.05, UPPER - ce * 0.04 + se * 0.06, se * 0.04 + ce * 0.06);
  }

  // Keeps elbow and claw above floor and slabs for any slider combination.
  function clearGround() {
    const up = robot.upInBody;
    const reachY = Math.sin(angles.base) * up.x + Math.cos(angles.base) * up.z;
    const originY = robot.body.position.y + MOUNT.dot(up);
    const pitch = angles.wristPitch - angles.elbow;
    const wristX = UPPER + FORE * Math.cos(angles.elbow);
    const wristY = -FORE * Math.sin(angles.elbow);
    const clear = (part, x, y, margin) => {
      part.getWorldPosition(tipWorld);
      const floor = environment.softHeightAt(tipWorld.x, tipWorld.z, debrisShare);
      angles.shoulder = raiseToClear(angles.shoulder, x, y, originY, reachY, up.y, floor + margin);
    };
    clear(elbowJoint, UPPER, 0, 0.07);
    clear(wristJoint, wristX, wristY, 0.06);
    clear(tip, wristX + GRIP * Math.cos(pitch), wristY + GRIP * Math.sin(pitch), tipMargin);
  }

  return {
    armRoot, tip, joints: [shoulderJoint, elbowJoint, wristJoint],
    clawOpening: () => claw,
    clawSettled: () => Math.abs(claw - clawTarget()) < 0.02,

    // True if the point can be gripped without moving the robot or touching the front legs.
    canReach(point) {
      inBody(point);
      const reach = Math.hypot(local.x, local.z);
      return reach > 0.5 && reach < 0.92 && Math.abs(Math.atan2(local.x, local.z)) < degToRad(55);
    },

    // Aims the grip point at a world position. Call every frame; returns true on arrival.
    reach(point, gripPitch = degToRad(-82)) {
      inBody(point);
      const base = Math.atan2(local.x, local.z);
      const planar = solveTwoLink(
        Math.hypot(local.x, local.z) - GRIP * Math.cos(gripPitch),
        local.y - GRIP * Math.sin(gripPitch), UPPER, FORE,
      );
      state.arm.base = radToDeg(base);
      state.arm.shoulder = clamp(radToDeg(planar.root), ...LIMITS.shoulder);
      state.arm.elbow = clamp(radToDeg(-planar.bend), ...LIMITS.elbow);
      state.arm.wristPitch = radToDeg(gripPitch - planar.root - planar.bend);
      return settled();
    },
    settled,

    // Takes the debris block if the claw is close enough.
    grab() {
      if (state.arm.holding || debris.parent !== scene) return false;
      if (tip.getWorldPosition(tipWorld).distanceTo(debris.position) > 0.14) return false;
      tip.attach(debris);
      state.arm.holding = true;
      return true;
    },

    release() {
      if (!state.arm.holding) return false;
      scene.attach(debris);
      state.arm.holding = false;
      debrisShare = 0; // the claw is still around the block: move away gradually
      return true;
    },

    reset() {
      for (const joint of JOINTS) angles[joint] = degToRad(state.arm[joint]);
      claw = state.arm.claw;
      tipMargin = 0.035;
      debrisShare = 0;
    },

    update(dt) {
      for (const joint of JOINTS) {
        angles[joint] = approach(angles[joint], degToRad(state.arm[joint]), 6, 1.7, dt);
      }
      claw = approach(claw, clawTarget(), 8, 1.4, dt);
      tipMargin = approach(tipMargin, state.arm.holding ? 0.075 : 0.035, 8, 0.2, dt);
      debrisShare = approach(debrisShare, state.gait.stepping ? 1 : 0, 8, 2, dt);
      clearGround();
      applyPose();
      state.arm.moving = !settled() || Math.abs(claw - clawTarget()) > 0.02;
    },
  };
}
