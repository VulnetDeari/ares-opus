// Left control panel and demo strip, generated from one declarative description.
// Every control has a `sync` step, so presets and demos move sliders and buttons too.
import { LEG_IDS, LEG_NAMES, LIMITS, POSES } from '../state.js';
import { el, textWriter, writer } from './dom.js';

const degrees = (v) => `${Math.round(v)}°`;
const meters = (v) => `${v.toFixed(2)} m`;
const percent = (v) => `${Math.round(v)} %`;

const button = (label, run, options = {}) => ({ type: 'button', label, run, ...options });
const toggle = (label, get, set, options = {}) => ({ type: 'toggle', label, get, set, ...options });
const slider = (label, range, step, format, get, set, options = {}) => ({ type: 'slider', label, range, step, format, get, set, ...options });

const inPose = (state, name) => Object.entries(POSES[name]).every(([key, value]) => state.body[key] === value);
const jointValue = (joint) => (state) => {
  const leg = state.legs[state.selectedLeg];
  return (leg.manual ?? leg.angles)[joint];
};

function describeSections(c) {
  const viewToggle = (label, key) => toggle(label, (s) => s.view[key], (on) => c.toggle(key, on), { always: true });
  const sensorToggle = (label, key) => toggle(label, (s) => s.sensors[key], (on) => c.toggle(key, on));
  const mission = (label, id) => button(`Mission: ${label}`, () => c.startMission(id), {
    active: (s) => s.mission?.id === id && s.mission.status === 'active',
  });

  return [
    { id: 'state', title: 'Robot State', short: 'State', items: [
      button('Reset Simulation', c.resetSimulation, { always: true }),
      button('Zero Pose', c.zeroPose),
      button('Emergency Shutdown', c.emergencyShutdown, { tone: 'danger' }),
      button('Reboot Systems', c.reboot, { always: true, disabled: (s) => s.power === 'booting' }),
      toggle('Autonomous Mode', (s) => s.autonomous, c.setAutonomous),
      viewToggle('Show Debug Frames', 'debugFrames'),
      viewToggle('Show Wireframe', 'wireframe'),
      viewToggle('Show Sensor Cones', 'sensorCones'),
    ] },
    { id: 'body', title: 'Body Controls', short: 'Body', items: [
      slider('Body Height', LIMITS.height, 0.01, meters, (s) => s.body.height, (v) => c.setBody('height', v)),
      slider('Body Yaw', LIMITS.yaw, 1, degrees, (s) => s.body.yaw, (v) => c.setBody('yaw', v)),
      slider('Body Pitch', LIMITS.pitch, 1, degrees, (s) => s.body.pitch, (v) => c.setBody('pitch', v)),
      slider('Body Roll', LIMITS.roll, 1, degrees, (s) => s.body.roll, (v) => c.setBody('roll', v)),
      button('Low Crawl Pose', c.lowCrawlPose, { active: (s) => inPose(s, 'crawl') }),
      button('High Clearance Pose', c.highClearancePose, { active: (s) => inPose(s, 'high') }),
      button('Stable Rescue Pose', c.stableRescuePose, { active: (s) => inPose(s, 'stable') }),
    ] },
    { id: 'gait', title: 'Locomotion', short: 'Gait', items: [
      button('Start Walk Cycle', c.startWalk, { active: (s) => s.gait.mode === 'walk' }),
      button('Stop Walk Cycle', c.stopWalk),
      button('Crawl Forward', c.crawlForward, { active: (s) => s.gait.mode === 'crawl' }),
      button('Rotate In Place', c.rotateInPlace, { active: (s) => s.gait.mode === 'rotate' }),
      button('Obstacle Climb Demo', c.obstacleClimb, { active: (s) => s.activity === 'Obstacle climb' }),
      slider('Walk Speed', LIMITS.speed, 1, percent, (s) => s.gait.speed, (v) => c.setGait('speed', v)),
      slider('Step Height', LIMITS.stepHeight, 1, percent, (s) => s.gait.stepHeight, (v) => c.setGait('stepHeight', v)),
    ] },
    { id: 'leg', title: 'Individual Leg Control', short: 'Leg', items: [
      { type: 'legs' },
      slider('Hip Rotation', LIMITS.hip, 1, degrees, jointValue('hip'), (v) => c.setJoint('hip', v), STANDING),
      slider('Knee Bend', LIMITS.knee, 1, degrees, jointValue('knee'), (v) => c.setJoint('knee', v), STANDING),
      slider('Ankle Angle', LIMITS.ankle, 1, degrees, jointValue('ankle'), (v) => c.setJoint('ankle', v), STANDING),
      button('Lift Foot', c.liftFoot, STANDING),
      button('Plant Foot', c.plantFoot, STANDING),
      button('Reset Leg', c.resetLeg, STANDING),
    ] },
    { id: 'arm', title: 'Robotic Arm', short: 'Arm', items: [
      slider('Shoulder Angle', LIMITS.shoulder, 1, degrees, (s) => s.arm.shoulder, (v) => c.setArm('shoulder', v)),
      slider('Elbow Angle', LIMITS.elbow, 1, degrees, (s) => s.arm.elbow, (v) => c.setArm('elbow', v)),
      slider('Wrist Rotation', LIMITS.wrist, 1, degrees, (s) => s.arm.wrist, (v) => c.setArm('wrist', v)),
      button('Open Claw', c.openClaw, { active: (s) => s.arm.claw === 1 }),
      button('Close Claw', c.closeClaw, { active: (s) => s.arm.claw === 0 }),
      button('Grab Debris Demo', c.grabDebris, { active: (s) => s.arm.scripted }),
      button('Release Debris', c.releaseDebris),
    ] },
    { id: 'sensors', title: 'Sensors', short: 'Sensors', items: [
      slider('Sensor Head Yaw', LIMITS.headYaw, 1, degrees, (s) => s.sensors.headYaw, (v) => c.setSensor('headYaw', v)),
      slider('Sensor Head Pitch', LIMITS.headPitch, 1, degrees, (s) => s.sensors.headPitch, (v) => c.setSensor('headPitch', v)),
      slider('Camera Mast Height', LIMITS.mast, 0.01, meters, (s) => s.sensors.mast, (v) => c.setSensor('mast', v)),
      sensorToggle('Lidar Scan', 'lidar'),
      sensorToggle('Thermal Scan', 'thermal'),
      sensorToggle('Search Light', 'searchLight'),
      button('Survivor Scan', c.survivorScan, { active: (s) => s.scan.active, disabled: (s) => s.scan.active }),
      button('Mark Target', c.markTarget),
    ] },
    { id: 'drone', title: 'Scout Drone', short: 'Drone', items: [
      button('Launch Drone', c.launchDrone, { disabled: (s) => s.drone.phase !== 'docked' }),
      button('Recall Drone', c.recallDrone, { disabled: (s) => ['docked', 'recalling'].includes(s.drone.phase) }),
      toggle('Drone Camera Feed', (s) => s.view.droneFeed, (on) => c.toggle('droneFeed', on)),
      slider('Drone Orbit Radius', LIMITS.orbit, 0.1, (v) => `${v.toFixed(1)} m`, (s) => s.drone.radius, c.setOrbit),
    ] },
    { id: 'missions', title: 'Mission Presets', short: 'Missions', items: [
      mission('Tunnel Inspection', 'tunnel'),
      mission('Collapsed Warehouse', 'warehouse'),
      mission('Survivor Search', 'survivor'),
      mission('Debris Removal', 'debris'),
      mission('System Failure Test', 'systems'),
      button('Auto Stabilize', c.autoStabilize, STABILIZE),
    ] },
  ];
}

const STANDING = { disabled: (s) => s.gait.stepping }; // single legs move only while the robot stands
const STABILIZE = { tone: 'attention', disabled: (s) => !s.fault.active || s.fault.recovering };

// The five headline moments plus the recovery action, always one click away.
const describeDemos = (c) => [
  button('Walk', c.startWalk, { active: (s) => s.gait.mode === 'walk' }),
  button('Lidar and thermal', c.scanDemo, { active: (s) => s.sensors.lidar && s.sensors.thermal }),
  button('Grab debris', c.grabDebris, { active: (s) => s.arm.scripted }),
  button('Drone orbit', c.droneDemo, { active: (s) => !['docked', 'recalling'].includes(s.drone.phase) }),
  button('System failure', () => c.startMission('systems'), { active: (s) => s.fault.active }),
  button('Auto Stabilize', c.autoStabilize, STABILIZE),
];

export function createControls(panel, demoStrip, commands, state, refresh) {
  const syncs = [];

  // Commands answer at once instead of waiting for the next interface tick.
  const act = (run) => (...values) => {
    run(...values);
    refresh();
  };

  const unavailable = (item) => (!item.always && state.power !== 'online') || Boolean(item.disabled?.(state));

  const render = {
    button(item) {
      const node = el('button', { type: 'button', className: 'button' }, item.label);
      if (item.tone) node.dataset.tone = item.tone;
      node.addEventListener('click', act(() => item.run()));
      const setDisabled = writer((value) => { node.disabled = value; });
      const setActive = writer((value) => node.setAttribute('aria-pressed', value));
      syncs.push(() => {
        setDisabled(unavailable(item));
        if (item.active) setActive(item.active(state));
      });
      return node;
    },

    toggle(item) {
      const input = el('input', { type: 'checkbox', role: 'switch' });
      input.addEventListener('change', act(() => item.set(input.checked)));
      syncs.push(() => {
        input.checked = item.get(state);
        input.disabled = unavailable(item);
      });
      return el('label', { className: 'toggle' }, input, el('span', {}, item.label));
    },

    slider(item) {
      const id = `slider-${item.label.toLowerCase().replaceAll(' ', '-')}`;
      const [min, max] = item.range;
      const input = el('input', { type: 'range', id, min, max, step: item.step });
      const output = el('output', { htmlFor: id });
      const setText = writer((text) => {
        output.textContent = text;
        input.setAttribute('aria-valuetext', text);
      });
      const setValue = writer((value) => {
        input.value = value;
        input.style.setProperty('--fill', `${((value - min) / (max - min)) * 100}%`);
      });
      input.addEventListener('input', act(() => {
        const value = Number(input.value);
        if (item.set(value) === false) input.value = item.get(state); // refused, the reason is in the feedback line
        else commands.report(`${item.label}: ${item.format(value)}`);
      }));
      syncs.push(() => {
        const value = item.get(state);
        setValue(value);
        setText(item.format(value));
        input.disabled = unavailable(item);
      });
      return el('div', { className: 'slider' }, el('label', { htmlFor: id }, item.label), input, output);
    },

    legs() {
      const node = el('div', { className: 'legs', role: 'group', ariaLabel: 'Select leg' });
      for (const id of LEG_IDS) {
        const choice = render.button(button(id, () => commands.selectLeg(id), { active: (s) => s.selectedLeg === id }));
        choice.setAttribute('aria-label', `${LEG_NAMES[id]} leg`);
        choice.title = `${LEG_NAMES[id]} leg`;
        node.append(choice);
      }
      const name = textWriter(node.appendChild(el('span', { className: 'leg-name' })));
      syncs.push(() => name(`${LEG_NAMES[state.selectedLeg]}${state.gait.stepping ? ': locked while moving' : ''}`));
      return node;
    },
  };

  const sections = describeSections(commands);
  panel.append(el('nav', { className: 'jump', ariaLabel: 'Control sections' },
    ...sections.map((section) => el('a', { href: `#section-${section.id}` }, section.short))));
  for (const section of sections) {
    const node = el('section', { className: 'group', id: `section-${section.id}` }, el('h2', {}, section.title));
    let row = null;
    for (const item of section.items) {
      if (row?.dataset.type !== item.type) {
        row = el('div', { className: `row row-${item.type}` });
        row.dataset.type = item.type;
        node.append(row);
      }
      row.append(render[item.type](item));
    }
    panel.append(node);
  }
  demoStrip.append(...describeDemos(commands).map(render.button));

  return { sync: () => syncs.forEach((sync) => sync()) };
}
