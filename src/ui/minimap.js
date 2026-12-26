// 2D canvases: top-down minimap and the activity timeline in the bottom bar.
import { ZONES } from '../environment.js';
import { prepareCanvas } from './dom.js';

const MAP_RADIUS = 8; // meters from the arena center to the map edge
const TIMELINE_SECONDS = 90;
const LANES = [['gait', 'Gait'], ['arm', 'Arm'], ['sensors', 'Sensors'], ['drone', 'Drone'], ['fault', 'Fault']];

export function drawMinimap(canvas, state, environment, palette) {
  const view = prepareCanvas(canvas);
  if (!view) return;
  const { ctx, width, height } = view;
  const scale = Math.min(width, height) / 2 / MAP_RADIUS;
  const toX = (x) => width / 2 + x * scale; // same orientation as the start view: tunnel on top
  const toY = (z) => height / 2 + z * scale;
  const circle = (x, z, r) => {
    ctx.beginPath();
    ctx.arc(toX(x), toY(z), r, 0, Math.PI * 2);
  };

  ctx.lineWidth = 1;
  ctx.strokeStyle = palette.line;
  ctx.beginPath();
  const reach = Math.ceil(width / 2 / scale / 2) * 2;
  for (let m = -reach; m <= reach; m += 2) {
    ctx.moveTo(toX(m), 0);
    ctx.lineTo(toX(m), height);
    ctx.moveTo(0, toY(m));
    ctx.lineTo(width, toY(m));
  }
  ctx.stroke();

  if (state.mission) {
    const { center, size } = ZONES[state.mission.id];
    ctx.strokeStyle = palette['accent-text'];
    ctx.setLineDash([4, 3]);
    ctx.strokeRect(toX(center.x - size[0] / 2), toY(center.z - size[1] / 2), size[0] * scale, size[1] * scale);
    ctx.setLineDash([]);
  }

  ctx.fillStyle = palette['line-strong'];
  for (const { x, z, r } of environment.obstacles) {
    circle(x, z, Math.max(1.5, r * scale * 0.8));
    ctx.fill();
  }

  // Liftable debris block, also while it is in the claw
  const debris = environment.debris.matrixWorld.elements;
  ctx.fillStyle = palette.warn;
  ctx.fillRect(toX(debris[12]) - 2.5, toY(debris[14]) - 2.5, 5, 5);

  // Target: search ring until located, filled afterwards
  const { target } = environment;
  ctx.strokeStyle = ctx.fillStyle = palette.error;
  ctx.lineWidth = 1.5;
  circle(target.x, target.z, state.target.located ? 4 : 7);
  if (state.target.located) ctx.fill();
  else ctx.stroke();
  const { marker } = state.target;
  if (marker) {
    ctx.strokeStyle = marker.confirmed ? palette.ok : palette['accent-text'];
    ctx.strokeRect(toX(marker.x) - 7, toY(marker.z) - 7, 14, 14);
  }

  const { drone, pose } = state;
  if (drone.phase !== 'docked') {
    ctx.strokeStyle = palette.info;
    ctx.lineWidth = 1;
    ctx.setLineDash([2, 3]);
    circle(pose.x, pose.z, drone.radius * scale);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  // Robot: body arrow plus six foot dots
  ctx.save();
  ctx.translate(toX(pose.x), toY(pose.z));
  ctx.rotate(-pose.heading + Math.PI);
  ctx.fillStyle = palette['accent-text'];
  ctx.beginPath();
  ctx.moveTo(0, -12);
  ctx.lineTo(7, 8);
  ctx.lineTo(-7, 8);
  ctx.fill();
  ctx.restore();

  ctx.fillStyle = palette.info;
  circle(drone.x, drone.z, drone.phase === 'docked' ? 2 : 3.5);
  ctx.fill();
}

export function drawTimeline(canvas, state, palette) {
  const view = prepareCanvas(canvas);
  if (!view) return;
  const { ctx, width, height } = view;
  const left = 58;
  const axis = 16;
  const lane = (height - axis) / LANES.length;
  const toX = (time) => left + (1 - (state.time - time) / TIMELINE_SECONDS) * (width - left);

  ctx.font = `11px ${palette.mono}`;
  ctx.textBaseline = 'middle';
  LANES.forEach(([key, label], row) => {
    const y = row * lane;
    ctx.fillStyle = palette.muted;
    ctx.fillText(label, 0, y + lane / 2);
    ctx.fillStyle = palette.control;
    ctx.fillRect(left, y + 2, width - left, lane - 4);
    ctx.fillStyle = key === 'fault' ? palette.error : key === 'gait' ? palette.accent : palette.info;
    let start = null;
    const flush = (end) => {
      if (start !== null) ctx.fillRect(toX(start), y + 2, Math.max(2, toX(end) - toX(start)), lane - 4);
      start = null;
    };
    for (const sample of state.history) {
      if (sample[key]) start ??= sample.time;
      else flush(sample.time);
    }
    flush(state.time);
  });

  // Log entries as ticks across all lanes
  for (const entry of state.log) {
    const x = toX(entry.time);
    if (x < left) continue;
    ctx.fillStyle = entry.level === 'info' ? palette['line-strong'] : palette[entry.level];
    ctx.fillRect(x - 1, 0, entry.level === 'info' ? 1 : 2, height - axis);
  }

  ctx.fillStyle = palette.muted;
  ctx.textAlign = 'center';
  for (let ago = TIMELINE_SECONDS - 15; ago > 0; ago -= 15) ctx.fillText(`-${ago} s`, toX(state.time - ago), height - axis / 2);
  ctx.textAlign = 'right';
  ctx.fillText('now', width, height - axis / 2);
  ctx.textAlign = 'left';
}
