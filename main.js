// Entry point: builds the simulation, binds the dashboard and runs the animation loop.
import { createStage } from './src/scene.js';
import { createSimulation } from './src/simulation.js';
import { createControls } from './src/ui/controls.js';
import { createTelemetryPanel } from './src/ui/telemetry.js';
import { drawMinimap, drawTimeline } from './src/ui/minimap.js';
import { readPalette } from './src/ui/dom.js';

const UI_INTERVAL = 80; // milliseconds between dashboard updates (about 12 per second)
const MAX_FRAME = 0.25; // seconds of simulation a single frame may catch up

const page = document.documentElement;
const byId = (id) => document.getElementById(id);

function showStartError(error) {
  console.warn('ARES OPUS could not start the 3D view:', error);
  byId('notice').querySelector('h2').textContent = '3D view could not start';
  byId('notice-text').textContent = 'This browser did not provide WebGL 2. Turn on hardware acceleration or open the page in a current version of Chrome, Edge, Firefox or Safari.';
  byId('notice-command').hidden = byId('notice-next').hidden = true;
  page.dataset.offlineHint = '';
}

function start() {
  const stage = createStage(byId('viewport'));
  const simulation = createSimulation(stage);
  const { state, commands, environment, drone } = simulation;

  const telemetry = createTelemetryPanel(byId('telemetry'), state);
  const controls = createControls(byId('controls'), byId('demos'), commands, state, () => syncInterface());
  let palette;

  function syncInterface() {
    controls.sync();
    telemetry.sync();
    drawMinimap(telemetry.map, state, environment, palette);
    drawTimeline(byId('timeline'), state, palette);
  }

  // --- Theme: dark by default, ?theme= or the switch decide, otherwise the system setting may change it
  const themeButton = byId('btn-theme-toggle');
  function setTheme(theme) {
    page.dataset.theme = theme;
    themeButton.textContent = theme === 'dark' ? 'Light mode' : 'Dark mode';
    palette = readPalette();
    simulation.applyTheme(theme);
    syncInterface();
  }
  themeButton.addEventListener('click', () => {
    const theme = page.dataset.theme === 'dark' ? 'light' : 'dark';
    const url = new URL(location.href);
    url.searchParams.set('theme', theme);
    history.replaceState(null, '', url);
    setTheme(theme);
  });
  matchMedia('(prefers-color-scheme: light)').addEventListener('change', (event) => {
    if (!new URLSearchParams(location.search).has('theme')) setTheme(event.matches ? 'light' : 'dark');
  });
  setTheme(page.dataset.theme);

  // --- Panel tabs (small screens)
  const tabs = [...byId('tabs').children];
  for (const tab of tabs) {
    tab.addEventListener('click', () => {
      document.body.dataset.tab = tab.dataset.tab;
      for (const other of tabs) other.setAttribute('aria-pressed', other === tab);
      syncInterface();
    });
  }

  // --- Animation loop
  const inset = { element: byId('feed'), camera: drone.camera };
  let lastFrame = performance.now();
  let lastSync = 0;
  function frame(now) {
    simulation.advance(Math.min(MAX_FRAME, Math.max(0, now - lastFrame) / 1000));
    lastFrame = now;
    if (now - lastSync > UI_INTERVAL) {
      lastSync = now;
      syncInterface();
    }
    stage.follow(state.pose.x, state.pose.z);
    stage.render(state.view.droneFeed && state.drone.phase !== 'docked' ? inset : null);
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  // Read and control hook for the automated checks in tests/.
  window.__ARES_OPUS__ = {
    state, commands, simulation,
    advance(seconds) {
      simulation.advance(seconds);
      syncInterface();
    },
  };
}

try {
  start();
} catch (error) {
  showStartError(error);
}
