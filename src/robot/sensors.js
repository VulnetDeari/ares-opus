// Sensor head, telescopic mast and all sensor visualizations.
import * as THREE from 'three';
import { angleDelta, approach, clamp, damp, degToRad, radToDeg } from './kinematics.js';
import { box, cylinder, group, mesh } from './materials.js';

const LIDAR_RANGE = 7.5;
const MAST_STAGES = 4;
const MAST_STAGE_LENGTH = 0.4;
const SCAN_SECONDS = 4.5;

const PALETTE = {
  dark: { lidar: '#38d6ff', thermal: '#ff6a2a', light: '#ffe9b0', camera: '#9db8ff', marker: '#ffc21a', confirmed: '#4be08a' },
  light: { lidar: '#00738f', thermal: '#c93a00', light: '#c98a00', camera: '#3450b8', marker: '#a86f00', confirmed: '#0b7a3e' },
};

// Translucent cone along +Z with soft edges, plus an outline for "Show Sensor Cones".
function createCone(angle, length) {
  const radius = Math.tan(angle) * length;
  const volumeMaterial = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, side: THREE.DoubleSide,
    uniforms: { color: { value: new THREE.Color() }, opacity: { value: 0 } },
    vertexShader: `varying float vDistance; varying float vFacing;
      void main() {
        vDistance = position.z / ${length.toFixed(2)};
        vec4 view = modelViewMatrix * vec4(position, 1.0);
        vFacing = abs(dot(normalize(normalMatrix * normal), normalize(-view.xyz)));
        gl_Position = projectionMatrix * view;
      }`,
    fragmentShader: `uniform vec3 color; uniform float opacity; varying float vDistance; varying float vFacing;
      void main() {
        gl_FragColor = vec4(color, opacity * pow(1.0 - vDistance, 1.4) * smoothstep(0.0, 0.7, vFacing));
      }`,
  });
  const cone = new THREE.ConeGeometry(radius, length, 48, 1, true).translate(0, -length / 2, 0).rotateX(-Math.PI / 2);
  const volume = new THREE.Mesh(cone, volumeMaterial);
  volume.renderOrder = 3;

  const points = [];
  for (let i = 0; i < 48; i += 1) {
    const a = (i / 48) * Math.PI * 2, b = ((i + 1) / 48) * Math.PI * 2;
    points.push(Math.cos(a) * radius, Math.sin(a) * radius, length, Math.cos(b) * radius, Math.sin(b) * radius, length);
    if (i % 12 === 0) points.push(0, 0, 0, Math.cos(a) * radius, Math.sin(a) * radius, length);
  }
  const outlineMaterial = new THREE.LineBasicMaterial({ transparent: true, opacity: 0.55, depthWrite: false });
  const outline = new THREE.LineSegments(
    new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(points, 3)), outlineMaterial);

  return {
    object: group('sensorCone', volume, outline),
    setColor(color, additive) {
      volumeMaterial.uniforms.color.value.set(color).convertLinearToSRGB();
      volumeMaterial.blending = additive ? THREE.AdditiveBlending : THREE.NormalBlending;
      outlineMaterial.color.set(color);
    },
    update(dt, active, strength, outlined) {
      const { opacity } = volumeMaterial.uniforms;
      opacity.value = approach(opacity.value, active ? strength : outlined ? strength * 0.35 : 0, 7, 3, dt);
      volume.visible = opacity.value > 0.004;
      outline.visible = outlined;
    },
  };
}

function createLidar(scene, scanPoints) {
  const uniforms = {
    color: { value: new THREE.Color() }, level: { value: 0 }, sweep: { value: 0 },
    origin: { value: new THREE.Vector3() }, scale: { value: 1 },
  };
  const trail = `float trail(float angle) { return fract((sweep - angle) / 6.2831853); }`;

  const fanMaterial = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, side: THREE.DoubleSide, uniforms,
    vertexShader: `varying vec2 vPlane;
      void main() { vPlane = position.xz; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`,
    fragmentShader: `uniform vec3 color; uniform float level; uniform float sweep; varying vec2 vPlane;
      ${trail}
      void main() {
        float r = length(vPlane) / ${LIDAR_RANGE.toFixed(1)};
        float t = trail(atan(vPlane.x, vPlane.y));
        float glow = exp(-t * 7.0) * 0.5 + smoothstep(0.012, 0.0, t) * 0.8;
        float rings = smoothstep(0.96, 1.0, cos(r * 6.2831853 * 5.0)) * 0.10 + smoothstep(0.985, 0.995, r) * 0.35;
        gl_FragColor = vec4(color, level * (glow * (1.0 - r * 0.75) + rings));
      }`,
  });
  const fan = new THREE.Mesh(new THREE.CircleGeometry(LIDAR_RANGE, 96).rotateX(-Math.PI / 2), fanMaterial);
  fan.renderOrder = 4;

  const pointMaterial = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms,
    vertexShader: `uniform float sweep; uniform float level; uniform float scale; uniform vec3 origin; varying float vGlow;
      ${trail}
      void main() {
        vec3 d = position - origin;
        vGlow = level * (0.3 + exp(-trail(atan(d.x, d.z)) * 3.0)) * smoothstep(${LIDAR_RANGE.toFixed(1)}, 5.5, length(d.xz));
        vec4 view = modelViewMatrix * vec4(position, 1.0);
        gl_Position = projectionMatrix * view;
        gl_PointSize = max(1.0, clamp(24.0 / -view.z, 2.2, 6.0) * scale);
      }`,
    fragmentShader: `uniform vec3 color; varying float vGlow;
      void main() {
        if (length(gl_PointCoord - 0.5) > 0.5) discard;
        gl_FragColor = vec4(mix(color, vec3(1.0), clamp(vGlow - 0.6, 0.0, 0.5)), vGlow);
      }`,
  });
  const cloud = new THREE.Points(
    new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(scanPoints, 3)), pointMaterial);
  cloud.frustumCulled = false;
  // Point size follows the height of the current view, so the small drone feed stays readable.
  const viewportSize = new THREE.Vector4();
  cloud.onBeforeRender = (renderer) => {
    uniforms.scale.value = renderer.getCurrentViewport(viewportSize).w / 850;
    pointMaterial.uniformsNeedUpdate = true;
  };
  scene.add(fan, cloud);

  return {
    uniforms,
    setColor(color, additive) {
      uniforms.color.value.set(color).convertLinearToSRGB();
      for (const material of [fanMaterial, pointMaterial]) {
        material.blending = additive ? THREE.AdditiveBlending : THREE.NormalBlending;
      }
    },
    update(dt, active, position) {
      uniforms.level.value = approach(uniforms.level.value, active ? 1 : 0, 5, 4, dt);
      fan.visible = cloud.visible = uniforms.level.value > 0.01;
      uniforms.sweep.value = (uniforms.sweep.value + dt * 2.6) % (Math.PI * 2);
      uniforms.origin.value.copy(position);
      fan.position.copy(position);
    },
  };
}

function createMarker(scene) {
  const material = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.95, depthTest: false });
  const part = (geometry, y) => {
    const object = new THREE.Mesh(geometry, material);
    object.position.y = y;
    object.renderOrder = 8;
    return object;
  };
  const pointer = part(new THREE.OctahedronGeometry(0.11).scale(1, 1.5, 1), 1.95);
  const marker = group('targetMarker', pointer,
    part(new THREE.CylinderGeometry(0.008, 0.008, 1.75, 6), 0.88),
    part(new THREE.RingGeometry(0.62, 0.67, 48).rotateX(-Math.PI / 2), 0.03),
    part(new THREE.RingGeometry(0.36, 0.38, 4).rotateX(-Math.PI / 2), 0.03));
  marker.visible = false;
  scene.add(marker);
  return { marker, material, pointer };
}

export function createSensors(scene, store, environment, robot) {
  const { state, log } = store;
  const m = robot.materials;

  // --- Sensor head: yaw stage, pitch stage, camera, thermal optic, lamp, lidar
  const sensorHead = group('sensorHead');
  sensorHead.position.set(0, 0.13, 0.42);
  const headPitch = group('headPitch');
  headPitch.position.y = 0.13;
  const collar = cylinder(0.075, 0.06, m.armorDark, 'y', 20, 0.055);
  collar.position.y = 0.025;
  sensorHead.add(collar, headPitch,
    box(0.03, 0.1, 0.07, m.joint, -0.155, 0.12, 0, 0.01), box(0.03, 0.1, 0.07, m.joint, 0.155, 0.12, 0, 0.01));

  const lens = (radius, material, x, y) => {
    const barrel = cylinder(radius * 1.3, 0.06, m.armorDark, 'z');
    barrel.position.set(x, y, 0.115);
    const glass = mesh(new THREE.SphereGeometry(radius, 20, 14, 0, Math.PI * 2, 0, Math.PI / 2).rotateX(Math.PI / 2), material, x, y, 0.135);
    glass.scale.z = 0.45;
    headPitch.add(barrel, glass);
  };
  headPitch.add(box(0.27, 0.13, 0.2, m.armor, 0, 0, 0, 0.03), box(0.2, 0.016, 0.21, m.yellow, 0, 0.066, 0, 0.004));
  lens(0.036, m.glass, 0, 0.005);
  lens(0.024, m.thermalGlass, -0.088, 0.012);
  lens(0.027, m.lampLed, 0.09, 0.012);
  const lidarPuck = cylinder(0.052, 0.05, m.armorDark, 'y', 28);
  lidarPuck.position.y = 0.105;
  const lidarSlit = box(0.03, 0.022, 0.108, m.statusLed, 0, 0.105, 0, 0.004);
  headPitch.add(lidarPuck, lidarSlit);
  robot.body.add(sensorHead);
  robot.addDebugFrame(headPitch);

  // --- Telescopic mast
  const mast = group('mast');
  mast.position.set(-0.18, 0.13, 0.1);
  const foot = cylinder(0.055, 0.05, m.armorDark, 'y', 20);
  mast.add(foot);
  const stages = [];
  let parent = mast;
  for (let i = 0; i <= MAST_STAGES; i += 1) {
    const stage = group(`mastStage${i}`);
    const radius = 0.04 - i * 0.0062;
    const tube = cylinder(radius, MAST_STAGE_LENGTH, i % 2 ? m.steel : m.armor, 'y', 18);
    tube.position.y = MAST_STAGE_LENGTH / 2;
    const lip = cylinder(radius + 0.006, 0.02, m.yellow, 'y', 18);
    lip.position.y = MAST_STAGE_LENGTH - 0.01;
    stage.add(tube, lip);
    parent.add(stage);
    if (i) stages.push(stage);
    parent = stage;
  }
  const mastCamera = group('mastCamera');
  mastCamera.position.y = MAST_STAGE_LENGTH + 0.045;
  const mastLens = cylinder(0.024, 0.04, m.glass, 'z', 18);
  mastLens.position.z = 0.07;
  mastCamera.add(box(0.1, 0.075, 0.12, m.armor, 0, 0, 0, 0.016), mastLens, box(0.104, 0.014, 0.05, m.yellow, 0, 0.03, -0.02, 0.003));
  parent.add(mastCamera);
  robot.body.add(mast);

  // --- Visualizations
  const cones = {
    camera: createCone(0.42, 2.6), thermal: createCone(0.5, 4.2),
    light: createCone(0.32, 5), mast: createCone(0.4, 2.2),
  };
  cones.camera.object.position.set(0, 0, 0.15);
  cones.thermal.object.position.set(-0.088, 0.01, 0.15);
  cones.light.object.position.set(0.09, 0.01, 0.15);
  cones.mast.object.position.set(0, 0, 0.09);
  headPitch.add(cones.camera.object, cones.thermal.object, cones.light.object);
  mastCamera.add(cones.mast.object);

  const spot = new THREE.SpotLight('#ffedc2', 0, 11, 0.36, 0.55, 1.2);
  spot.position.copy(cones.light.object.position);
  spot.target.position.set(0.09, 0, 4);
  headPitch.add(spot, spot.target);

  const lidar = createLidar(scene, environment.scanPoints);
  const { marker, material: markerMaterial, pointer } = createMarker(scene);
  let palette = PALETTE.dark;

  const servo = { yaw: 0, pitch: 0, mast: 0 };
  const origin = new THREE.Vector3();
  const direction = new THREE.Vector3();
  const anomaly = { seconds: 0, reported: false };

  // Bearing of the hidden target relative to the robot front, in radians.
  const targetBearing = () => angleDelta(state.pose.heading,
    Math.atan2(environment.target.x - state.pose.x, environment.target.z - state.pose.z));
  const rangeQuality = () => clamp(1.15 - state.target.distance / 9, 0.05, 1);

  // Ends a running scan without a result and leaves the head to its slider.
  function stopScan() {
    if (!state.scan.active) return;
    state.scan.active = false;
    log('Survivor scan aborted', 'warn');
  }

  function updateScan(dt) {
    const { scan, sensors, target } = state;
    if (!scan.active) return;
    if (!sensors.thermal) { // the scan needs the thermal camera
      stopScan();
      return;
    }
    scan.progress = Math.min(1, scan.progress + dt / SCAN_SECONDS);
    const bearing = clamp(radToDeg(targetBearing()), -140, 140);
    const sweep = Math.sin(scan.progress * Math.PI * 4) * 55 * (1 - scan.progress);
    sensors.headYaw = clamp(bearing * scan.progress + sweep, -150, 150);
    if (scan.progress < 1) return;
    scan.active = false;
    target.located = true;
    updateTarget(Infinity); // report the final value at once
    log(`Possible survivor located: ${Math.round(target.probability)} %, ${target.distance.toFixed(1)} m`, 'ok');
  }

  // Survivor probability follows range, view direction and active sensors.
  function updateTarget(dt) {
    const { target, sensors } = state;
    target.distance = Math.hypot(environment.target.x - state.pose.x, environment.target.z - state.pose.z);
    const facing = Math.max(0, Math.cos(targetBearing() - servo.yaw));
    const live = rangeQuality() * ((sensors.thermal ? 66 : 6) * (0.4 + 0.6 * facing) + (sensors.lidar ? 8 : 0));
    const probability = target.located ? Math.max(live, 78 + 20 * rangeQuality()) : live;
    target.probability = damp(target.probability, probability, 3, dt);
  }

  // The thermal camera reports the target once it has been in view for a moment.
  function updateAnomaly(dt) {
    const bearing = targetBearing();
    const inView = state.sensors.thermal && !state.scan.active && Math.cos(bearing - servo.yaw) > 0.4;
    if (!state.sensors.thermal) anomaly.reported = false;
    anomaly.seconds = inView ? anomaly.seconds + dt : 0;
    if (anomaly.seconds < 1 || anomaly.reported) return;
    anomaly.reported = true;
    log(`Thermal anomaly detected: bearing ${Math.round(radToDeg(bearing))}°`, 'warn');
  }

  return {
    sensorHead, mast, mastCamera, marker, stopScan,

    startScan() {
      state.scan.active = true;
      state.scan.progress = 0;
      state.sensors.thermal = true;
      log('Survivor scan started');
    },

    // Confirmed targets are pinned; otherwise the marker drops where the sensor head points.
    markTarget() {
      if (state.target.located) {
        state.target.marker = { x: environment.target.x, z: environment.target.z, confirmed: true };
      } else {
        headPitch.getWorldPosition(origin);
        headPitch.getWorldDirection(direction);
        const range = direction.y < -0.05 ? clamp(-origin.y / direction.y, 1, 5) : 5;
        state.target.marker = { x: origin.x + direction.x * range, z: origin.z + direction.z * range, confirmed: false };
      }
      const { x, z, confirmed } = state.target.marker;
      log(`Target marked at x ${x.toFixed(1)}, z ${z.toFixed(1)} (${confirmed ? 'confirmed' : 'unconfirmed'})`, confirmed ? 'ok' : 'info');
    },

    reset() {
      servo.yaw = servo.pitch = servo.mast = 0;
    },

    applyTheme(theme) {
      palette = PALETTE[theme];
      const additive = theme === 'dark';
      lidar.setColor(palette.lidar, additive);
      cones.camera.setColor(palette.camera, additive);
      cones.mast.setColor(palette.camera, additive);
      cones.thermal.setColor(palette.thermal, additive);
      cones.light.setColor(palette.light, additive);
    },

    update(dt) {
      const { sensors, view } = state;
      const on = state.power === 'online';
      updateScan(dt);
      updateTarget(dt);
      updateAnomaly(dt);

      servo.yaw = approach(servo.yaw, degToRad(sensors.headYaw), 8, 3, dt);
      servo.pitch = approach(servo.pitch, degToRad(sensors.headPitch), 8, 2, dt);
      servo.mast = approach(servo.mast, sensors.mast, 5, 0.8, dt);
      sensorHead.rotation.y = servo.yaw;
      headPitch.rotation.x = -servo.pitch;
      for (const stage of stages) stage.position.y = servo.mast / MAST_STAGES;
      mastCamera.rotation.y = servo.yaw * 0.6;

      cones.camera.update(dt, false, 0.3, view.sensorCones);
      cones.mast.update(dt, false, 0.3, view.sensorCones);
      cones.thermal.update(dt, on && sensors.thermal, 0.2, view.sensorCones);
      cones.light.update(dt, on && sensors.searchLight, 0.26, view.sensorCones);
      spot.intensity = approach(spot.intensity, on && sensors.searchLight ? 26 : 0, 9, 400, dt);

      if (on && sensors.lidar) lidarSlit.rotation.y += dt * 14;
      lidar.update(dt, on && sensors.lidar, lidarPuck.getWorldPosition(origin));

      const pin = state.target.marker;
      marker.visible = Boolean(pin);
      if (pin) {
        marker.position.set(pin.x, 0, pin.z);
        markerMaterial.color.set(pin.confirmed ? palette.confirmed : palette.marker);
        pointer.rotation.y = state.time * 1.6;
        pointer.position.y = 1.95 + Math.sin(state.time * 2.4) * 0.05;
      }
    },
  };
}
