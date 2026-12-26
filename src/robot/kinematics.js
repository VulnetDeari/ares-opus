// Planar joint math shared by the six legs and the robotic arm.
import { MathUtils } from 'three';

export const { clamp, damp, degToRad, radToDeg } = MathUtils;

const EARLY = 0.8; // see raiseToClear

export const easeInOut = (t) => t * t * (3 - 2 * t);

// Eased servo motion with a speed limit. Frame-rate independent.
export function approach(current, target, gain, maxSpeed, dt) {
  const step = (target - current) * (1 - Math.exp(-gain * dt));
  return current + clamp(step, -maxSpeed * dt, maxSpeed * dt);
}

// Shortest signed rotation between two headings.
export function angleDelta(from, to) {
  return Math.atan2(Math.sin(to - from), Math.cos(to - from));
}

// Two-link inverse kinematics with the middle joint on the upper side.
// Returns the root angle and the (negative) bend of the middle joint.
export function solveTwoLink(reach, up, lengthA, lengthB) {
  const distance = clamp(
    Math.hypot(reach, up), Math.abs(lengthA - lengthB) + 0.02, lengthA + lengthB - 0.002,
  );
  const rootInner = Math.acos(clamp(
    (lengthA ** 2 + distance ** 2 - lengthB ** 2) / (2 * lengthA * distance), -1, 1));
  const middleInner = Math.acos(clamp(
    (lengthA ** 2 + lengthB ** 2 - distance ** 2) / (2 * lengthA * lengthB), -1, 1));
  return { root: Math.atan2(up, reach) + rootInner, bend: middleInner - Math.PI };
}

// Raises the root angle of a rigid planar chain just enough to keep its tip above `minY`.
// (tipX, tipY): tip in the chain frame at root angle 0.
// originY: world height of the root joint. reachY / upY: world-Y share of the chain axes.
// A tip that hangs almost straight down is moved outwards early: at the lowest point of its circle
// a tiny change in length would otherwise throw the chain to one side.
export function raiseToClear(root, tipX, tipY, originY, reachY, upY, minY) {
  const amplitude = Math.hypot(tipX, tipY) * Math.hypot(reachY, upY);
  const phase = Math.atan2(tipY, tipX) + Math.atan2(reachY, upY);
  const depth = (originY - minY) / amplitude;
  const lowest = depth > EARLY ? -Math.asin(EARLY) - (depth - EARLY) / Math.sqrt(1 - EARLY ** 2)
    : -Math.asin(Math.max(depth, -1));
  return Math.max(root, lowest - phase);
}
