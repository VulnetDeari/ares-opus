// World-planted feet, alternating tripod gait and path following.
import { Vector3 } from 'three';
import { LEG_IDS } from '../state.js';
import { angleDelta, clamp, damp, degToRad, easeInOut, radToDeg } from './kinematics.js';

const TRIPOD_A = ['FL', 'MR', 'RL']; // the other tripod is FR, ML, RR
const FOOT_RADIUS = 1.35; // distance from robot center to the outer feet
const MAX_STRIDE = 0.42;
const FREE_WALK_RADIUS = 1.4; // free walking circles inside this clear zone
const TURN_SPEED = 1.25;
const PAD_RADIUS = 0.087;
const MAX_ARC = 0.5; // highest swing arc over an obstacle

// Swing progress at which `easeInOut` reaches the value `s`.
const easeInverse = (s) => 0.5 - Math.sin(Math.asin(1 - 2 * clamp(s, 0, 1)) / 3);

// Smooth ground: the foot moves in one sweep. Obstacles: up first, then across, then down.
const SWEEP = { across: (t) => easeInOut(t), at: easeInverse, rise: (t) => Math.sin(Math.PI * t) };
const HURDLE = {
  across: (t) => easeInOut(clamp((t - 0.15) / 0.7, 0, 1)),
  at: (s) => 0.15 + 0.7 * easeInverse(s),
  rise: (t) => 1 - (1 - 2 * t) ** 4,
};

export function createLocomotion(state, legs, terrain) {
  const velocity = { forward: 0, turn: 0 };
  const support = { y: 0, pitch: 0, roll: 0 };
  const feet = LEG_IDS.map((id) => ({
    id, home: legs[id].home, tripod: TRIPOD_A.includes(id) ? 0 : 1,
    pos: new Vector3(), from: new Vector3(), groundY: 0, swinging: false,
    goal: new Vector3(), aim: new Vector3(), arc: 0, style: SWEEP, // current swing
  }));
  const landing = new Vector3();
  const beat = { active: false, tripod: 0, t: 0, rate: 0 };
  let settling = false;
  let path = [];
  let finalHeading = 0;

  // Foot home position for a robot pose that has moved on by `ahead` seconds.
  function homeAhead(foot, ahead, out) {
    const heading = state.pose.heading + velocity.turn * ahead;
    const travel = velocity.forward * ahead;
    const mid = state.pose.heading + (velocity.turn * ahead) / 2;
    const sin = Math.sin(heading), cos = Math.cos(heading);
    out.x = state.pose.x + Math.sin(mid) * travel + cos * foot.home.x + sin * foot.home.z;
    out.z = state.pose.z + Math.cos(mid) * travel - sin * foot.home.x + cos * foot.home.z;
    terrain.placeFoot(out);
    return out;
  }

  const needsStep = (foot) => !state.legs[foot.id].manual
    && Math.hypot(homeAhead(foot, 0, landing).x - foot.pos.x, landing.z - foot.pos.z) > 0.035;

  // Calls `visit(top, enter, leave)` for each obstacle under a swing, with its share of the way.
  function eachCrossing({ from, aim }, visit) {
    for (const b of terrain.barriers()) {
      let enter = 0, leave = 1;
      for (const [axis, half] of [['x', b.hx], ['z', b.hz]]) {
        const travel = aim[axis] - from[axis] || 1e-9;
        const near = (b[axis] - Math.sign(travel) * (half + PAD_RADIUS) - from[axis]) / travel;
        const far = (b[axis] + Math.sign(travel) * (half + PAD_RADIUS) - from[axis]) / travel;
        enter = Math.max(enter, near);
        leave = Math.min(leave, far);
      }
      if (enter < leave) visit(b.top, enter, leave);
    }
  }

  // Arc height that carries the pad over every edge on its way.
  function arcFor(foot, lift) {
    const { from, aim, style } = foot;
    let arc = lift;
    eachCrossing(foot, (top, enter, leave) => {
      for (const s of [enter, leave]) {
        if (s === 0 || s === 1) continue; // the foot starts or ends on top
        const t = style.at(s);
        arc = Math.max(arc, (top + 0.02 - from.y - (aim.y - from.y) * s) / style.rise(t));
      }
    });
    return Math.min(arc, Math.max(lift, MAX_ARC));
  }

  function startBeat(tripod, moving) {
    beat.active = true;
    beat.tripod = tripod;
    beat.t = 0;
    for (const foot of feet) {
      if (foot.tripod !== tripod || state.legs[foot.id].manual) continue;
      if (moving || needsStep(foot)) {
        foot.swinging = true;
        foot.from.copy(foot.pos);
        foot.arc = null;
      }
    }
  }

  const footSpeed = () => Math.abs(velocity.forward) + Math.abs(velocity.turn) * FOOT_RADIUS;
  const beatRate = () => clamp(footSpeed() / MAX_STRIDE, 1.7, 3.6);

  function updateGait(dt, ready) {
    const moving = footSpeed() > 0.02;
    if (moving) settling = true;

    if (!beat.active && ready) {
      if (moving) startBeat(beat.tripod, true);
      else if (settling) {
        const waiting = feet.find(needsStep);
        if (waiting) startBeat(waiting.tripod, false);
        else settling = false;
      }
    }
    if (!beat.active) return;

    beat.rate = beatRate();
    beat.t = Math.min(1, beat.t + dt * beat.rate);
    const ahead = moving ? (1 - beat.t + 0.5) / beat.rate : 0;
    const lift = 0.05 + (state.gait.stepHeight / 100) * 0.3;

    for (const foot of feet) {
      if (!foot.swinging) continue;
      const legLift = state.legs[foot.id].status === 'error' ? lift * 0.45 : lift;
      if (beat.t < 0.6) homeAhead(foot, ahead, foot.goal); // the last part of a swing keeps its landing point
      if (foot.arc === null) { // first frame of the swing
        foot.aim.copy(foot.goal);
        foot.style = SWEEP;
        eachCrossing(foot, () => { foot.style = HURDLE; });
        foot.arc = arcFor(foot, legLift);
      } else {
        foot.aim.lerp(foot.goal, beat.t === 1 ? 1 : 1 - Math.exp(-30 * dt));
        foot.arc = damp(foot.arc, arcFor(foot, legLift), 30, dt);
      }
      const s = foot.style.across(beat.t);
      foot.pos.lerpVectors(foot.from, foot.aim, s);
      foot.groundY = foot.pos.y;
      foot.pos.y += foot.style.rise(beat.t) * foot.arc;
      if (beat.t === 1) foot.swinging = false;
    }
    if (beat.t === 1) {
      beat.active = false;
      beat.tripod = 1 - beat.tripod;
    }
  }

  // Height and slope of the ground under the six feet.
  function updateSupport(dt) {
    const mean = (test) => {
      let sum = 0, n = 0;
      for (const foot of feet) if (test(foot.id)) { sum += foot.groundY; n += 1; }
      return sum / n;
    };
    const slope = (rise, span) => Math.atan2(rise, span) * 0.7;
    support.y = damp(support.y, mean(() => true), 5, dt);
    support.pitch = damp(support.pitch, slope(mean((id) => id[0] === 'F') - mean((id) => id[0] === 'R'), 1.9), 5, dt);
    support.roll = damp(support.roll, slope(mean((id) => id[1] === 'L') - mean((id) => id[1] === 'R'), 2), 5, dt);
  }

  function followPath(cruise) {
    while (path.length) {
      const dx = path[0].x - state.pose.x, dz = path[0].z - state.pose.z;
      const distance = Math.hypot(dx, dz);
      if (distance < (path.length > 1 ? 0.5 : 0.08)) {
        path.shift();
        continue;
      }
      let error = angleDelta(state.pose.heading, Math.atan2(dx, dz));
      let direction = 1;
      if (Math.abs(error) > 2 && distance < 1) { // short corrections are walked backwards
        error = angleDelta(state.pose.heading, Math.atan2(-dx, -dz));
        direction = -1;
      }
      const alignment = Math.abs(error) > 0.9 ? 0 : Math.cos(error) ** 3;
      return {
        forward: direction * Math.min(cruise, distance * 1.8) * alignment,
        turn: clamp(error * 3, -TURN_SPEED, TURN_SPEED),
      };
    }
    const error = angleDelta(state.pose.heading, finalHeading);
    if (Math.abs(error) < 0.01 && Math.abs(velocity.forward) < 0.02) setMode('idle');
    return { forward: 0, turn: clamp(error * 3, -TURN_SPEED, TURN_SPEED) };
  }

  // Free walking curves back towards the clear zone instead of running into rubble.
  function freeWalk(cruise) {
    const distance = Math.hypot(state.pose.x, state.pose.z);
    if (distance < FREE_WALK_RADIUS) return { forward: cruise, turn: 0 };
    const error = angleDelta(state.pose.heading, Math.atan2(-state.pose.x, -state.pose.z));
    // Slows down while it still heads outwards, so the feet stay off the rubble at any speed
    const edge = clamp((distance - FREE_WALK_RADIUS) / 0.6, 0, 1);
    const speed = 1 - edge * (1 - Math.max(0, Math.cos(error)));
    return { forward: cruise * speed, turn: cruise ? clamp(error * 1.6, -1, 1) : 0 };
  }

  function drive() {
    const speed = state.gait.speed / 100;
    switch (state.gait.mode) {
      case 'walk': return freeWalk(0.95 * speed);
      case 'crawl': return freeWalk(0.5 * speed);
      case 'rotate': return { forward: 0, turn: 1.1 * speed };
      case 'path': return followPath(0.4 + 0.5 * speed); // sequences keep moving at 0 % walk speed
      default: return {
        forward: 0,
        turn: clamp(angleDelta(state.pose.heading, degToRad(state.body.yaw)) * 3, -TURN_SPEED, TURN_SPEED),
      };
    }
  }

  const standing = () => state.gait.mode === 'idle' && !beat.active && !settling;

  function setMode(mode) {
    state.gait.mode = mode;
    if (mode !== 'idle') state.gait.stepping = true;
    if (mode !== 'path') path = [];
    if (mode === 'idle') state.body.yaw = radToDeg(state.pose.heading);
  }

  return {
    feet, support, setMode,

    // Queues waypoints and a final heading. `standing()` reports the arrival.
    follow(points, heading) {
      setMode('path');
      path = points;
      finalHeading = heading;
    },
    standing,

    // Stops at once: swinging feet still land, no further steps are taken.
    halt() {
      setMode('idle');
      velocity.forward = velocity.turn = 0;
      settling = false;
    },

    // Puts one foot down at the given spot (used when manual leg control ends).
    plant(id, x, z) {
      const foot = feet.find((f) => f.id === id);
      terrain.placeFoot(foot.pos.set(x, 0, z));
      foot.groundY = foot.pos.y;
      foot.swinging = false;
    },
    homeOf: (id) => homeAhead(feet.find((f) => f.id === id), 0, new Vector3()),

    // Places all feet at their neutral position for the current pose.
    reset() {
      velocity.forward = velocity.turn = 0;
      Object.assign(beat, { active: false, tripod: 0, t: 0 });
      settling = false;
      path = [];
      for (const foot of feet) {
        homeAhead(foot, 0, foot.pos);
        foot.groundY = foot.pos.y;
        foot.swinging = false;
      }
      Object.assign(support, { y: 0, pitch: 0, roll: 0 });
    },

    // `ready`: false while a leg is still on its way down, so the robot waits with all other feet planted.
    update(dt, ready) {
      if (state.power === 'online') {
        const command = ready ? drive() : { forward: 0, turn: 0 };
        velocity.forward = damp(velocity.forward, command.forward, 8, dt);
        velocity.turn = damp(velocity.turn, command.turn, 8, dt);
      } else velocity.forward = velocity.turn = 0;

      state.pose.heading = angleDelta(0, state.pose.heading + velocity.turn * dt);
      state.pose.x += Math.sin(state.pose.heading) * velocity.forward * dt;
      state.pose.z += Math.cos(state.pose.heading) * velocity.forward * dt;
      if (state.gait.mode !== 'idle') state.body.yaw = radToDeg(state.pose.heading);

      updateGait(dt, ready);
      updateSupport(dt);
      state.gait.stepping = !standing();
    },

    // Half a stride in the robot frame: a planted foot moves between `home + out` and `home - out`.
    strideOf(foot, out) {
      const seconds = 0.5 / beatRate();
      return out.set(velocity.turn * foot.home.z, 0, velocity.forward - velocity.turn * foot.home.x).multiplyScalar(seconds);
    },

    // Swing progress of a foot: null while planted.
    swingOf: (foot) => (foot.swinging ? beat.t : null),
  };
}
