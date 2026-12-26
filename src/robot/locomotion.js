// World-planted feet, alternating tripod gait and path following.
import { Vector3 } from 'three';
import { LEG_IDS } from '../state.js';
import { angleDelta, clamp, damp, degToRad, easeInOut, radToDeg } from './kinematics.js';

const TRIPOD_A = ['FL', 'MR', 'RL']; // the other tripod is FR, ML, RR
const FOOT_RADIUS = 1.35; // distance from robot center to the outer feet
const MAX_STRIDE = 0.42;
const FREE_WALK_RADIUS = 1.4; // free walking circles inside this clear zone
const TURN_SPEED = 1.25;

export function createLocomotion(state, legs, terrain) {
  const velocity = { forward: 0, turn: 0 };
  const support = { y: 0, pitch: 0, roll: 0 };
  const feet = LEG_IDS.map((id) => ({
    id, home: legs[id].home, tripod: TRIPOD_A.includes(id) ? 0 : 1,
    pos: new Vector3(), from: new Vector3(), groundY: 0, swinging: false,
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
    terrain.clearDebris(out);
    out.y = terrain.heightAt(out.x, out.z);
    return out;
  }

  const needsStep = (foot) => !state.legs[foot.id].manual
    && Math.hypot(homeAhead(foot, 0, landing).x - foot.pos.x, landing.z - foot.pos.z) > 0.035;

  function startBeat(tripod, moving) {
    beat.active = true;
    beat.tripod = tripod;
    beat.t = 0;
    for (const foot of feet) {
      if (foot.tripod !== tripod || state.legs[foot.id].manual) continue;
      if (moving || needsStep(foot)) {
        foot.swinging = true;
        foot.from.copy(foot.pos);
      }
    }
  }

  function updateGait(dt) {
    const footSpeed = Math.abs(velocity.forward) + Math.abs(velocity.turn) * FOOT_RADIUS;
    const moving = footSpeed > 0.02;
    if (moving) settling = true;

    if (!beat.active) {
      if (moving) startBeat(beat.tripod, true);
      else if (settling) {
        const waiting = feet.find(needsStep);
        if (waiting) startBeat(waiting.tripod, false);
        else settling = false;
      }
    }
    if (!beat.active) return;

    beat.rate = clamp(footSpeed / MAX_STRIDE, 1.7, 3.6);
    beat.t = Math.min(1, beat.t + dt * beat.rate);
    const ahead = moving ? (1 - beat.t + 0.5) / beat.rate : 0;
    const lift = 0.05 + (state.gait.stepHeight / 100) * 0.3;

    for (const foot of feet) {
      if (!foot.swinging) continue;
      homeAhead(foot, ahead, landing);
      const s = easeInOut(beat.t);
      const legLift = state.legs[foot.id].status === 'error' ? lift * 0.45 : lift;
      foot.pos.lerpVectors(foot.from, landing, s);
      foot.pos.y += Math.sin(Math.PI * beat.t) * legLift;
      foot.groundY = foot.from.y + (landing.y - foot.from.y) * s;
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
    const speed = distance > FREE_WALK_RADIUS + 0.9 ? Math.max(0, Math.cos(error)) : 1;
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

  function setMode(mode) {
    state.gait.mode = mode;
    if (mode !== 'path') path = [];
    if (mode === 'idle') state.body.yaw = radToDeg(state.pose.heading);
  }

  return {
    feet, support, setMode,

    // Queues waypoints and a final heading, then reports arrival through `arrived()`.
    follow(points, heading) {
      setMode('path');
      path = points;
      finalHeading = heading;
    },
    arrived: () => state.gait.mode !== 'path' && !beat.active && !settling,

    // Stops at once: swinging feet still land, no further steps are taken.
    halt() {
      setMode('idle');
      velocity.forward = velocity.turn = 0;
      settling = false;
    },

    // Puts one foot down at the given spot (used when manual leg control ends).
    plant(id, x, z) {
      const foot = feet.find((f) => f.id === id);
      foot.pos.set(x, terrain.heightAt(x, z), z);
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

    update(dt) {
      if (state.power === 'online') {
        const command = drive();
        velocity.forward = damp(velocity.forward, command.forward, 8, dt);
        velocity.turn = damp(velocity.turn, command.turn, 8, dt);
      } else velocity.forward = velocity.turn = 0;

      state.pose.heading = angleDelta(0, state.pose.heading + velocity.turn * dt);
      state.pose.x += Math.sin(state.pose.heading) * velocity.forward * dt;
      state.pose.z += Math.cos(state.pose.heading) * velocity.forward * dt;
      if (state.gait.mode !== 'idle') state.body.yaw = radToDeg(state.pose.heading);

      updateGait(dt);
      updateSupport(dt);
    },

    // Swing progress of a foot: null while planted.
    swingOf: (foot) => (foot.swinging ? beat.t : null),
  };
}
