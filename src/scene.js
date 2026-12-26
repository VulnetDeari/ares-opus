// Renderer, cameras, lights, theme and the picture-in-picture pass for the drone feed.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const THEMES = {
  dark: { sky: '#0b0e11', fog: [9, 24], exposure: 1.1, hemi: ['#8fa9bd', '#1b1712', 0.55], key: 2.7, rim: 2.4, env: 0.42 },
  light: { sky: '#d9dee1', fog: [13, 32], exposure: 0.98, hemi: ['#ffffff', '#a9a59b', 1.5], key: 2.5, rim: 0.7, env: 0.75 },
};
const HOME_VIEW = { offset: new THREE.Vector3(-4, 1.8, 3.75), target: new THREE.Vector3(0, 0.55, 0) };

// Small light-box scene that gives the metal parts something to reflect.
function createReflections(renderer) {
  const studio = new THREE.Scene();
  const panel = (color, intensity, w, h, position) => {
    const object = new THREE.Mesh(new THREE.PlaneGeometry(w, h),
      new THREE.MeshBasicMaterial({ color: new THREE.Color(color).multiplyScalar(intensity), side: THREE.DoubleSide }));
    object.position.set(...position);
    object.lookAt(0, 0, 0);
    studio.add(object);
  };
  studio.background = new THREE.Color('#20262b');
  panel('#fff1d6', 9, 6, 3, [2, 7, 4]);
  panel('#cfe6ff', 6, 8, 2, [-6, 3, -5]);
  panel('#ffffff', 3, 2, 6, [8, 2, -2]);
  const generator = new THREE.PMREMGenerator(renderer);
  const { texture } = generator.fromScene(studio, 0.04);
  generator.dispose();
  return texture;
}

export function createStage(container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.shadowMap.autoUpdate = false; // refreshed once per frame, not once per pass
  container.prepend(renderer.domElement);
  const canvas = renderer.domElement;
  canvas.tabIndex = 0;
  canvas.setAttribute('role', 'application');
  canvas.setAttribute('aria-label', '3D view of the ARES OPUS robot in the disaster test arena. Arrow keys pan, Shift and arrow keys orbit.');

  const scene = new THREE.Scene();
  scene.background = new THREE.Color();
  scene.fog = new THREE.Fog('#000000', 10, 25);
  scene.environment = createReflections(renderer);

  const camera = new THREE.PerspectiveCamera(36, 1, 0.05, 80);
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.09;
  controls.minDistance = 1.4;
  controls.maxDistance = 15;
  controls.maxPolarAngle = 1.53;
  controls.listenToKeyEvents(canvas);

  const hemi = new THREE.HemisphereLight();
  const key = new THREE.DirectionalLight('#fff0d8');
  key.castShadow = true;
  key.shadow.mapSize.set(1024, 1024);
  key.shadow.bias = -0.0004;
  key.shadow.normalBias = 0.03;
  Object.assign(key.shadow.camera, { left: -5.5, right: 5.5, top: 5.5, bottom: -5.5, near: 1, far: 20 });
  const rim = new THREE.DirectionalLight('#9ec9ff');
  scene.add(hemi, key, key.target, rim, rim.target);

  const focus = new THREE.Vector3(); // robot position the camera currently follows
  const step = new THREE.Vector3();

  function resize() {
    const { clientWidth: width, clientHeight: height } = container;
    if (!width || !height) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    // Narrow viewports get a wider lens, so the whole robot stays in frame.
    camera.fov = camera.aspect < 1.25 ? Math.min(62, 36 * (1.25 / camera.aspect) ** 0.8) : 36;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container);
  resize();

  function resetView() {
    focus.set(0, 0, 0);
    camera.position.copy(HOME_VIEW.offset);
    controls.target.copy(HOME_VIEW.target);
    controls.update();
  }
  resetView();

  return {
    scene, camera, controls, renderer, resetView,

    // Keeps the robot in view while preserving the orbit, zoom and pan chosen by the user.
    follow(x, z) {
      step.set(x, 0, z).sub(focus);
      focus.add(step);
      camera.position.add(step);
      controls.target.add(step);
      key.position.set(x - 3.2, 8, z + 3.8);
      key.target.position.set(x, 0, z);
      rim.position.set(x + 4.5, 4, z - 6);
      rim.target.position.set(x, 0.5, z);
    },

    applyTheme(name) {
      const theme = THEMES[name];
      scene.background.set(theme.sky);
      scene.fog.color.set(theme.sky);
      [scene.fog.near, scene.fog.far] = theme.fog;
      scene.environmentIntensity = theme.env;
      renderer.toneMappingExposure = theme.exposure;
      hemi.color.set(theme.hemi[0]);
      hemi.groundColor.set(theme.hemi[1]);
      hemi.intensity = theme.hemi[2];
      key.intensity = theme.key;
      rim.intensity = theme.rim;
    },

    // `inset`: optional second camera with a DOM element that marks its screen area.
    render(inset) {
      controls.update();
      renderer.shadowMap.needsUpdate = true;
      renderer.render(scene, camera);
      if (!inset) return;
      const frame = inset.element.getBoundingClientRect();
      const base = canvas.getBoundingClientRect();
      if (!frame.width) return;
      const area = [frame.left - base.left, base.bottom - frame.bottom, frame.width, frame.height];
      inset.camera.aspect = frame.width / frame.height;
      inset.camera.updateProjectionMatrix();
      renderer.setScissorTest(true);
      renderer.setScissor(...area);
      renderer.setViewport(...area);
      renderer.render(scene, inset.camera);
      renderer.setScissorTest(false);
      renderer.setViewport(0, 0, base.width, base.height);
    },
  };
}
