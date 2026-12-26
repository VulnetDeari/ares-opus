// Right telemetry panel, mode indicator, viewport overlays and command feedback.
import { currentMode, formatTime, LEG_NAMES } from '../state.js';
import { el, textWriter, writer } from './dom.js';

const LEG_ROWS = ['FL', 'FR', 'ML', 'MR', 'RL', 'RR']; // laid out like the robot seen from above

const above = (warn, error) => (v) => (v >= error ? 'error' : v >= warn ? 'warn' : 'info');
const below = (warn, error) => (v) => (v <= error ? 'error' : v <= warn ? 'warn' : 'info');

// label, value, text, meter range, alarm level
const SYSTEM_ROWS = [
  ['Power level', (t) => t.power, (v) => `${v.toFixed(1)} %`, [0, 100], below(30, 15)],
  ['Motor temperature', (t) => t.motorTemp, (v) => `${v.toFixed(1)} °C`, [20, 110], above(68, 85)],
  ['Hydraulic pressure', (t) => t.hydraulics, (v) => `${Math.round(v)} bar`, [0, 250], below(178, 120)],
  ['CPU load', (t) => t.cpu, (v) => `${Math.round(v)} %`, [0, 100], above(80, 95)],
  ['Signal strength', (t) => t.signal, (v) => `${Math.round(v)} %`, [0, 100], below(60, 25)],
  ['Damage level', (t) => t.damage, (v) => `${Math.round(v)} %`, [0, 100], above(8, 15)],
];
const activity = (key) => (s) => (s.sensors[key] ? 'Active' : 'Inactive');
const SENSOR_ROWS = [
  ['Lidar', activity('lidar')],
  ['Thermal', activity('thermal')],
  ['Search light', activity('searchLight')],
  ['Survivor probability', (s) => `${Math.round(s.target.probability)} %`],
  ['Distance to target', (s) => `${s.target.distance.toFixed(1)} m`],
  ['Obstacle density', (s) => `${Math.round(s.telemetry.obstacleDensity)} %`],
];

function scanText({ scan, target }) {
  if (scan.active) return `Scanning ${Math.round(scan.progress * 100)} %`;
  return target.located ? 'Survivor located' : 'Not started';
}

export function createTelemetryPanel(panel, state) {
  const syncs = [];
  const section = (id, title, ...content) => {
    const node = el('section', { className: `group ${id}` }, el('h2', {}, title), ...content);
    panel.append(node);
    return node;
  };

  // --- System status
  const system = el('dl', { className: 'readouts' });
  for (const [label, read, format, [min, max], alarm] of SYSTEM_ROWS) {
    const fill = el('i');
    const value = el('span');
    const row = el('div', { className: 'readout' }, el('dt', {}, label),
      el('dd', {}, el('span', { className: 'meter', ariaHidden: 'true' }, fill), value));
    const setText = textWriter(value);
    const setFill = writer((width) => { fill.style.transform = `scaleX(${width})`; });
    const setLevel = writer((level) => { row.dataset.level = level; });
    system.append(row);
    syncs.push(() => {
      const v = read(state.telemetry);
      setText(format(v));
      setFill(Math.min(1, Math.max(0, (v - min) / (max - min))).toFixed(2));
      setLevel(state.power === 'online' ? alarm(v) : 'info');
    });
  }
  const plainRow = (list, label, read) => {
    const value = el('dd');
    const row = el('div', { className: 'readout' }, el('dt', {}, label), value);
    list.append(row);
    const setText = writer((text) => {
      value.textContent = text;
      row.dataset.active = text === 'Active';
    });
    syncs.push(() => setText(read(state)));
  };
  plainRow(system, 'Current mode', currentMode);
  section('system', 'System Status', system);

  // --- Sensor data
  const sensorList = el('dl', { className: 'readouts' });
  for (const [label, read] of SENSOR_ROWS) plainRow(sensorList, label, read);
  plainRow(sensorList, 'Survivor scan', scanText);
  const scanBar = el('progress', { max: 1, value: 0, ariaLabel: 'Survivor scan progress in telemetry' });
  section('sensor-data', 'Sensor Data', sensorList, scanBar);

  // --- Leg status
  const legGrid = el('ul', { className: 'leg-status' });
  for (const id of LEG_ROWS) {
    const status = el('span');
    const cell = el('li', { title: `${LEG_NAMES[id]} leg` }, el('b', {}, id), status);
    legGrid.append(cell);
    const setStatus = writer((value) => {
      status.textContent = value;
      cell.dataset.status = value;
    });
    syncs.push(() => setStatus(state.legs[id].status));
  }
  section('legs-data', 'Leg Status', legGrid);

  // --- Minimap (drawn by minimap.js)
  const map = el('canvas', { className: 'map', role: 'img',
    ariaLabel: 'Top-down map with robot, debris, target and drone' });
  const legend = el('ul', { className: 'legend' }, ...['Robot', 'Debris', 'Target', 'Drone']
    .map((name) => el('li', { className: `key-${name.toLowerCase()}` }, name)));
  section('map-data', 'Mini Map', map, legend);

  // --- Mission log, newest entry first
  const logList = el('ol', { className: 'log', role: 'log', tabIndex: 0, ariaLabel: 'Mission log' });
  section('log-data', 'Mission Log', logList);
  let shown = 0;
  let newest = null;
  syncs.push(() => {
    if (newest && !state.log.includes(newest)) { // simulation was reset
      logList.replaceChildren();
      shown = 0;
    }
    const fresh = Math.min(state.logCount - shown, state.log.length);
    if (!fresh) return;
    for (const entry of state.log.slice(-fresh)) {
      const item = el('li', {}, el('time', {}, formatTime(entry.time)), ` ${entry.text}`);
      item.dataset.level = entry.level;
      logList.prepend(item);
    }
    while (logList.children.length > state.log.length) logList.lastChild.remove();
    shown = state.logCount;
    newest = state.log.at(-1);
  });

  // --- Top bar, bottom bar and viewport overlays
  const byId = (id) => document.getElementById(id);
  const mode = byId('mode');
  const setMode = textWriter(byId('mode-text'));
  const setModeLevel = writer((level) => { mode.dataset.level = level; });
  const setClock = textWriter(byId('clock'));
  const setFeedback = textWriter(byId('feedback-text'));
  const setFeedbackLevel = writer((level) => { byId('feedback').dataset.level = level; });
  const alert = byId('alert');
  const setAlert = writer((text) => {
    alert.hidden = !text;
    alert.textContent = text;
  });
  const setAlertLevel = writer((level) => { alert.dataset.level = level; });
  const scan = byId('scan');
  const overlayBar = byId('scan-bar');
  const setScanValue = textWriter(byId('scan-value'));
  const feed = byId('feed');
  const feedStatus = byId('feed-status');

  function alertText() {
    if (state.power === 'shutdown') return 'All systems offline. Press Reboot Systems to restart.';
    if (state.power === 'booting') return `Rebooting: ${Math.round(state.bootProgress * 100)} %`;
    if (state.fault.recovering) return 'Auto stabilize: redistributing load';
    if (state.fault.active) return `Left middle leg overload, motors at ${Math.round(state.telemetry.motorTemp)} °C`;
    return '';
  }

  syncs.push(() => {
    const failing = state.power === 'shutdown' || (state.fault.active && !state.fault.recovering);
    setMode(currentMode(state));
    setModeLevel(failing ? 'error' : state.power === 'booting' || state.fault.recovering ? 'warn' : 'info');
    setClock(formatTime(state.time));
    setFeedback(state.feedback.text);
    setFeedbackLevel(state.feedback.level);
    setAlert(alertText());
    setAlertLevel(failing ? 'error' : 'warn');
    scan.hidden = !state.scan.active;
    scanBar.hidden = !state.scan.active;
    overlayBar.value = scanBar.value = state.scan.progress;
    setScanValue(`${Math.round(state.scan.progress * 100)} %`);
    feed.hidden = !state.view.droneFeed;
    feedStatus.hidden = state.drone.phase !== 'docked';
  });

  return { map, sync: () => syncs.forEach((sync) => sync()) };
}

