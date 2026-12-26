// One parametric leg module, instantiated six times.
// Hierarchy: leg_<ID> > hipJoint > upperLeg > kneeJoint > lowerLeg > ankleJoint > foot
import * as THREE from 'three';
import { solveTwoLink, raiseToClear, clamp, degToRad } from './kinematics.js';
import { box, cylinder, mesh, group, createPiston } from './materials.js';

export const LEG = { coxa: 0.13, femur: 0.66, tibia: 0.84, foot: 0.1, pad: 0.085, stance: 0.62 };

// Hip position on the chassis and outward direction. Forward is +Z, left is +X.
const MOUNTS = {
  FL: { x: 0.36, z: 0.46, yaw: -40 }, ML: { x: 0.4, z: 0, yaw: 0 }, RL: { x: 0.36, z: -0.46, yaw: 40 },
  FR: { x: -0.36, z: 0.46, yaw: -140 }, MR: { x: -0.4, z: 0, yaw: 180 }, RR: { x: -0.36, z: -0.46, yaw: 140 },
};

const Y_AXIS = new THREE.Vector3(0, 1, 0);
const Z_AXIS = new THREE.Vector3(0, 0, 1);
const X_AXIS = new THREE.Vector3(1, 0, 0);
const local = new THREE.Vector3();
const up = new THREE.Vector3();
const point = new THREE.Vector3();

// Outline of the foot pad in the ankle frame: lower and upper rim.
const PAD_OUTLINE = [LEG.foot, LEG.foot - 0.032].flatMap((depth) => Array.from({ length: 12 }, (_, i) => {
  const a = (i / 12) * Math.PI * 2;
  return new THREE.Vector3(Math.cos(a) * LEG.pad, -depth, Math.sin(a) * LEG.pad);
}));

// Geometry is identical for all legs, so the six instances share it.
function buildParts(m) {
  const shin = new THREE.CylinderGeometry(0.032, 0.066, LEG.tibia - 0.16, 4, 1);
  shin.rotateY(Math.PI / 4).rotateZ(-Math.PI / 2);
  return {
    housing: cylinder(0.088, 0.17, m.armorDark, 'y'),
    plate: box(LEG.femur - 0.06, 0.1, 0.022, m.armor),
    tibiaShell: mesh(shin, m.armor),
  };
}

let sharedParts = null;

export function createLeg(id, m) {
  sharedParts ??= buildParts(m);
  const side = id[1] === 'L' ? -1 : 1; // positive hip angle swings the foot forward on both sides
  const mountYaw = degToRad(MOUNTS[id].yaw);

  const root = group(`leg_${id}`);
  root.position.set(MOUNTS[id].x, 0, MOUNTS[id].z);
  root.rotation.y = mountYaw;

  // Hip: vertical bearing plus the coxa block that carries the upper leg.
  const hipJoint = group('hipJoint');
  const cap = cylinder(0.062, 0.03, m.yellow, 'y');
  cap.position.y = 0.1;
  const coxaPin = cylinder(0.062, 0.19, m.joint, 'z');
  coxaPin.position.x = LEG.coxa;
  hipJoint.add(sharedParts.housing.clone(), cap, box(0.13, 0.1, 0.1, m.armorDark, 0.075, 0, 0), coxaPin);

  // Upper leg: two side plates around a core beam.
  const upperLeg = group('upperLeg');
  upperLeg.position.x = LEG.coxa;
  for (const z of [-0.062, 0.062]) {
    const plate = sharedParts.plate.clone();
    plate.position.set(LEG.femur / 2, 0, z);
    upperLeg.add(plate);
  }
  upperLeg.add(
    box(LEG.femur - 0.12, 0.06, 0.09, m.armorDark, LEG.femur / 2, 0, 0),
    box(0.2, 0.012, 0.15, m.yellow, LEG.femur * 0.52, 0.055, 0, 0.004),
  );

  const kneeJoint = group('kneeJoint');
  kneeJoint.position.x = LEG.femur;
  const kneeLed = cylinder(0.026, 0.2, id === 'ML' ? m.faultLed : m.statusLed, 'z', 16);
  kneeJoint.add(cylinder(0.07, 0.18, m.joint, 'z'), kneeLed);

  // Lower leg: tapered shin with a hazard guard.
  const lowerLeg = group('lowerLeg');
  const shell = sharedParts.tibiaShell.clone();
  shell.position.x = LEG.tibia / 2 + 0.02;
  lowerLeg.add(shell, box(0.24, 0.024, 0.1, m.hazardShort, 0.22, 0.062, 0, 0.006),
    box(0.14, 0.13, 0.1, m.armorDark, 0.03, 0, 0));

  const ankleJoint = group('ankleJoint');
  ankleJoint.position.x = LEG.tibia;
  ankleJoint.rotation.order = 'ZXY';
  ankleJoint.add(cylinder(0.04, 0.1, m.joint, 'z', 16));

  const foot = group('foot');
  const strut = cylinder(0.024, LEG.foot - 0.03, m.steel, 'y', 12);
  strut.position.y = -(LEG.foot - 0.03) / 2;
  const ring = cylinder(0.055, 0.022, m.yellow, 'y', 20);
  ring.position.y = -LEG.foot + 0.042;
  const pad = cylinder(LEG.pad, 0.032, m.rubber, 'y', 20, LEG.pad * 0.8);
  pad.position.y = -LEG.foot + 0.016;
  foot.add(strut, ring, pad);

  const hipPiston = createPiston(m, 0.2, 0.2);
  const kneePiston = createPiston(m, 0.24, 0.28);
  hipJoint.add(hipPiston.object);
  upperLeg.add(kneePiston.object);

  root.add(hipJoint);
  hipJoint.add(upperLeg);
  upperLeg.add(kneeJoint);
  kneeJoint.add(lowerLeg);
  lowerLeg.add(ankleJoint);
  ankleJoint.add(foot);

  // Joint angles in radians. `swivel` is the passive sideways tilt of the foot pad.
  const angles = { hip: 0, lift: 0, knee: 0, ankle: 0, swivel: 0 };

  // Foot orientation that keeps the pad level. `upInBody`: world up in the body frame.
  function levelFoot(out, upInBody) {
    up.copy(upInBody)
      .applyAxisAngle(Y_AXIS, -(mountYaw + side * out.hip))
      .applyAxisAngle(Z_AXIS, -(out.lift - out.knee));
    out.swivel = Math.asin(clamp(up.z, -1, 1));
    return Math.atan2(-up.x, up.y);
  }

  return {
    id, root, angles, joints: [hipJoint, kneeJoint, ankleJoint], foot,

    // Neutral foot position relative to the robot center.
    home: {
      x: MOUNTS[id].x + Math.cos(mountYaw) * (LEG.coxa + LEG.stance),
      z: MOUNTS[id].z - Math.sin(mountYaw) * (LEG.coxa + LEG.stance),
    },

    // Inverse kinematics for an ankle position given in the body frame.
    solve(ankleInBody, upInBody, out) {
      local.copy(ankleInBody).sub(root.position).applyAxisAngle(Y_AXIS, -mountYaw);
      out.hip = side * Math.atan2(-local.z, local.x);
      const planar = solveTwoLink(Math.hypot(local.x, local.z) - LEG.coxa, local.y, LEG.femur, LEG.tibia);
      out.lift = planar.root;
      out.knee = -planar.bend;
      out.ankle = levelFoot(out, upInBody);
      return out;
    },

    // Raises the leg until knee, ankle and the whole foot pad are above `groundY`, whatever the
    // angles of the body and the joints are.
    clearGround(out, upInBody, bodyY, groundY) {
      levelFoot(out, upInBody);
      up.copy(upInBody).applyAxisAngle(Y_AXIS, -(mountYaw + side * out.hip)); // world up in the hip frame
      const { x: reachY, y: upY, z: sideY } = up;
      const originY = bodyY + root.position.dot(upInBody) + LEG.coxa * reachY;
      const clear = (p, margin) => {
        out.lift = raiseToClear(out.lift, p.x, p.y, originY + p.z * sideY, reachY, upY, groundY + margin);
      };
      clear(point.set(LEG.femur, 0, 0), 0.075);
      const shin = (p) => {
        p.x += LEG.tibia;
        p.applyAxisAngle(Z_AXIS, -out.knee).x += LEG.femur;
        return p;
      };
      clear(shin(point.set(0, 0, 0)), 0.065);
      for (const rim of PAD_OUTLINE) {
        clear(shin(point.copy(rim).applyAxisAngle(X_AXIS, out.swivel).applyAxisAngle(Z_AXIS, out.ankle)), 0);
      }
    },

    // Writes `angles` to the joint hierarchy.
    apply() {
      hipJoint.rotation.y = side * angles.hip;
      upperLeg.rotation.z = angles.lift;
      kneeJoint.rotation.z = -angles.knee;
      ankleJoint.rotation.set(angles.swivel, 0, angles.ankle);

      const cl = Math.cos(angles.lift), sl = Math.sin(angles.lift);
      hipPiston.update(0.09, -0.07, LEG.coxa + cl * 0.34 + sl * 0.05, sl * 0.34 - cl * 0.05);
      const ck = Math.cos(angles.knee), sk = Math.sin(angles.knee);
      kneePiston.update(0.2, 0.085, LEG.femur - ck * 0.05 + sk * 0.1, sk * 0.05 + ck * 0.1);
    },
  };
}
