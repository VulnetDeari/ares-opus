// Disaster test arena: grid floor, rubble, beams, tunnel, warehouse racks, climb slabs,
// the liftable debris block and the abstract heat-signature target.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { clamp, damp } from './robot/kinematics.js';
import { glowTexture, hazardTexture, standard } from './robot/materials.js';

// Stage positions. `station`: where the robot stands, `focus`: what it looks at.
export const ZONES = {
  tunnel: { station: { x: 0, z: -3.95 }, focus: { x: 0, z: -7 }, center: { x: 0, z: -6.4 }, size: [4.4, 4.4] },
  warehouse: { station: { x: 1.5, z: -1.4 }, focus: { x: 4.5, z: -3.8 }, center: { x: 4.6, z: -3.6 }, size: [3.6, 3.6] },
  survivor: { station: { x: 1.5, z: 0.2 }, focus: { x: 4.4, z: 0.2 }, center: { x: 4.4, z: 0.2 }, size: [2.8, 3] },
  debris: { station: { x: 0, z: 0 }, focus: { x: 0, z: 1.5 }, center: { x: 0, z: 1.45 }, size: [2.6, 1.3] },
  systems: { station: { x: 0, z: 0 }, focus: { x: 0, z: 1 }, center: { x: 0, z: 0 }, size: [3.9, 3.9] },
};

export const DEBRIS_SIZE = 0.16;
const DEBRIS_HOME = { x: 0, z: 1.5 };

// Climbable concrete slabs (axis-aligned): center, half extents, top height.
const SLABS = [
  { x: -3.3, z: 0, hx: 0.35, hz: 1.6, top: 0.13 },
  { x: -4.25, z: 0, hx: 0.65, hz: 1.7, top: 0.26 },
  { x: -5.2, z: 0, hx: 0.35, hz: 1.6, top: 0.13 },
];
const PAD_SPACE = 0.1; // foot pad radius plus margin
export const CLIMB = { start: { x: -1.5, z: 0 }, top: { x: -4.25, z: 0 }, end: { x: -7, z: 0 } };

// Seeded random numbers keep the arena identical on every load.
function createRandom(seed) {
  let s = seed;
  return (min = 0, max = 1) => {
    s = (s * 16807) % 2147483647;
    return min + ((s - 1) / 2147483646) * (max - min);
  };
}

function floorTexture(random) {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 512;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#8f8f8f';
  ctx.fillRect(0, 0, 512, 512);
  for (let i = 0; i < 2600; i += 1) {
    const v = Math.floor(random(95, 185));
    ctx.fillStyle = `rgba(${v},${v},${v},${random(0.05, 0.22)})`;
    const r = random(0.5, 9) * random();
    ctx.beginPath();
    ctx.arc(random(0, 512), random(0, 512), r + 0.4, 0, Math.PI * 2);
    ctx.fill();
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(12, 12);
  texture.anisotropy = 8;
  return texture;
}

export function createEnvironment(scene) {
  const random = createRandom(4711);
  const root = new THREE.Group();
  root.name = 'environment';
  scene.add(root);

  const concrete = standard('#7d7f7e', 0.02, 0.94, { flatShading: true });
  const concreteDark = standard('#5d605f', 0.02, 0.96, { flatShading: true });
  const rust = standard('#7a4a33', 0.55, 0.62);
  const steel = standard('#59636b', 0.7, 0.5);
  const hazard = standard('#ffffff', 0.05, 0.7, { map: hazardTexture(8, 1) });
  const crateMaterial = standard('#6f6047', 0.05, 0.85);

  const obstacles = []; // { x, z, r } footprints for the minimap and the density readout
  const scanPoints = []; // surface samples that light up under the lidar sweep

  function samplePoints(object, count) {
    object.updateWorldMatrix(true, false);
    const position = object.geometry.attributes.position;
    const index = object.geometry.index;
    const triangles = (index ? index.count : position.count) / 3;
    const corner = (t, k) => new THREE.Vector3().fromBufferAttribute(
      position, index ? index.getX(t * 3 + k) : t * 3 + k).applyMatrix4(object.matrixWorld);
    for (let i = 0; i < count; i += 1) {
      const t = Math.floor(random(0, triangles - 0.001));
      let u = random(), v = random();
      if (u + v > 1) { u = 1 - u; v = 1 - v; }
      const a = corner(t, 0);
      const p = a.clone().addScaledVector(corner(t, 1).sub(a), u).addScaledVector(corner(t, 2).sub(a), v);
      if (p.y > 0.03) scanPoints.push(p.x, p.y, p.z);
    }
  }

  function place(geometry, material, position, rotation = [0, 0, 0], samples = 0) {
    const object = new THREE.Mesh(geometry, material);
    object.position.set(...position);
    object.rotation.set(...rotation);
    object.castShadow = object.receiveShadow = true;
    root.add(object);
    if (samples) samplePoints(object, samples * 2);
    return object;
  }

  // Box with displaced vertices: reads as broken concrete.
  function brokenGeometry(w, h, d, roughness = 0.12) {
    const geometry = new THREE.BoxGeometry(w, h, d, 3, 2, 3);
    const position = geometry.attributes.position;
    const offsets = new Map(); // shared corners must move together
    for (let i = 0; i < position.count; i += 1) {
      const key = [position.getX(i), position.getY(i), position.getZ(i)].map((n) => n.toFixed(3)).join();
      if (!offsets.has(key)) {
        const amount = roughness * Math.min(w, h, d);
        offsets.set(key, [random(-amount, amount), random(-amount, amount), random(-amount, amount)]);
      }
      const o = offsets.get(key);
      position.setXYZ(i, position.getX(i) + o[0], position.getY(i) + o[1], position.getZ(i) + o[2]);
    }
    geometry.computeVertexNormals();
    return geometry;
  }

  function block(x, z, w, h, d, yaw, { y = h / 2 - 0.03, tilt = 0, rebar = 0, material = concrete } = {}) {
    const object = place(brokenGeometry(w, h, d), material, [x, y, z], [tilt, yaw, tilt * 0.6], 130);
    for (let i = 0; i < rebar; i += 1) {
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, random(0.3, 0.6), 6), rust);
      rod.position.set(random(-w / 3, w / 3), h / 2 + 0.1, random(-d / 3, d / 3));
      rod.rotation.set(random(-0.5, 0.5), 0, random(-0.5, 0.5));
      rod.castShadow = true;
      object.add(rod);
    }
    obstacles.push({ x, z, r: Math.hypot(w, d) / 2 });
    return object;
  }

  const beamShape = new THREE.Shape();
  [[-0.1, -0.12], [0.1, -0.12], [0.1, -0.09], [0.018, -0.09], [0.018, 0.09], [0.1, 0.09],
    [0.1, 0.12], [-0.1, 0.12], [-0.1, 0.09], [-0.018, 0.09], [-0.018, -0.09], [-0.1, -0.09]]
    .forEach(([x, y], i) => (i ? beamShape.lineTo(x, y) : beamShape.moveTo(x, y)));

  // I-beam between two points.
  function beam(from, to, material = rust) {
    const a = new THREE.Vector3(...from), b = new THREE.Vector3(...to);
    const geometry = new THREE.ExtrudeGeometry(beamShape, { depth: a.distanceTo(b), bevelEnabled: false });
    const object = place(geometry, material, from);
    object.lookAt(b);
    samplePoints(object, 180);
    return object;
  }

  // --- Floor and grid -------------------------------------------------------
  const floorMaterial = standard('#ffffff', 0.1, 0.9, { map: floorTexture(random) });
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(60, 60).rotateX(-Math.PI / 2), floorMaterial);
  floor.receiveShadow = true;
  root.add(floor);

  const gridMaterial = (opacity) => new THREE.LineBasicMaterial({ transparent: true, opacity, depthWrite: false });
  function grid(size, step, material, y) {
    const points = [];
    // Short segments: lines that pass behind the camera are clipped away by some drivers.
    for (let p = -size; p <= size + 1e-6; p += step) {
      for (let q = -size; q < size; q += 2.5) points.push(p, y, q, p, y, q + 2.5, q, y, p, q + 2.5, y, p);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    root.add(new THREE.LineSegments(geometry, material));
  }
  const gridMinor = gridMaterial(0.2);
  const gridMajor = gridMaterial(0.42);
  grid(15, 0.5, gridMinor, 0.004);
  grid(15, 2.5, gridMajor, 0.006);

  const paint = new THREE.MeshBasicMaterial({ color: '#f2b90c', transparent: true, opacity: 0.42, depthWrite: false });
  const ring = new THREE.Mesh(new THREE.RingGeometry(2.2, 2.24, 96).rotateX(-Math.PI / 2), paint);
  ring.position.y = 0.008;
  root.add(ring);
  for (let i = 0; i < 12; i += 1) {
    const tick = new THREE.Mesh(new THREE.PlaneGeometry(0.03, i % 3 ? 0.1 : 0.24).rotateX(-Math.PI / 2), paint);
    const a = (i / 12) * Math.PI * 2;
    tick.position.set(Math.sin(a) * 2.36, 0.008, Math.cos(a) * 2.36);
    tick.rotation.y = a;
    root.add(tick);
  }

  // --- Tunnel (rear) --------------------------------------------------------
  const TUNNEL = { z: -4.9, depth: 4.2, radius: 1.75 };
  const portal = new THREE.Shape();
  [[-2.6, 0], [-2.75, 1.5], [-2.3, 2.45], [-1.2, 2.75], [-0.4, 2.5], [0.5, 2.85], [1.5, 2.6], [2.5, 2.2], [2.7, 1], [2.6, 0]]
    .forEach(([x, y], i) => (i ? portal.lineTo(x, y) : portal.moveTo(x, y)));
  portal.lineTo(TUNNEL.radius, 0);
  portal.absarc(0, 0, TUNNEL.radius, 0, Math.PI, false);
  portal.lineTo(-2.6, 0);
  place(new THREE.ExtrudeGeometry(portal, { depth: 0.45, bevelEnabled: false }), concrete, [0, 0, TUNNEL.z - 0.45], [0, 0, 0], 700);
  const tube = new THREE.CylinderGeometry(TUNNEL.radius + 0.02, TUNNEL.radius + 0.02, TUNNEL.depth, 28, 4, true, Math.PI / 2, Math.PI);
  tube.rotateX(Math.PI / 2);
  const lining = standard('#4b4f50', 0.05, 0.95, { side: THREE.DoubleSide, flatShading: true });
  place(tube, lining, [0, 0, TUNNEL.z - 0.4 - TUNNEL.depth / 2], [0, 0, 0], 700);
  for (let i = 0; i < 4; i += 1) {
    place(new THREE.TorusGeometry(TUNNEL.radius - 0.03, 0.055, 6, 28, Math.PI), steel, [0, 0, TUNNEL.z - 0.7 - i * 1.1]);
  }
  place(new THREE.TorusGeometry(TUNNEL.radius + 0.1, 0.07, 6, 40, Math.PI), hazard, [0, 0, TUNNEL.z + 0.02]);
  block(-0.5, TUNNEL.z - 4.3, 2.4, 1.5, 0.9, 0.2, { tilt: 0.1 }); // collapsed far end
  block(1.1, TUNNEL.z - 4, 1.2, 0.8, 0.8, -0.4);
  block(-2.45, -4.5, 0.55, 0.45, 0.5, 0.9, { rebar: 2 });
  obstacles.push({ x: -2.2, z: -7, r: 0.7 }, { x: 2.2, z: -7, r: 0.7 });
  beam([-3.1, 0.1, -4.2], [-1.6, 2.75, -5]);

  // --- Collapsed wall with the hidden target (left) -------------------
  const target = new THREE.Vector3(4.4, 0.2, 0.2);
  const facing = Math.atan2(-target.x, -target.z); // opening faces the arena center
  const shelter = (offsetSide, offsetFront) => [
    target.x + Math.cos(facing) * offsetSide + Math.sin(facing) * offsetFront,
    target.z - Math.sin(facing) * offsetSide + Math.cos(facing) * offsetFront,
  ];
  const slab = (side, front, y, w, h, d, lean) => {
    const [x, z] = shelter(side, front);
    place(brokenGeometry(w, h, d, 0.16), concrete, [x, y, z], [0, facing, lean, 'YXZ'], 260);
  };
  slab(-0.55, -0.05, 0.62, 0.16, 1.55, 2.0, -0.62);
  slab(0.62, 0, 0.55, 0.16, 1.45, 1.9, 0.72);
  obstacles.push({ x: target.x, z: target.z, r: 0.95 });
  block(...shelter(-1.15, 0.7), 0.6, 0.42, 0.5, 0.7, { rebar: 2 });
  block(...shelter(1.25, 0.55), 0.5, 0.36, 0.55, 0.2);
  block(...shelter(0.1, -1.35), 1.5, 1.0, 0.5, facing, { rebar: 4, material: concreteDark });
  beam([shelter(-1.5, 0.3)[0], 0.1, shelter(-1.5, 0.3)[1]], [shelter(0.9, -0.2)[0], 1.55, shelter(0.9, -0.2)[1]], steel);

  // --- Collapsed warehouse (rear left) --------------------------------------
  for (const [x, z, lean] of [[4, -4.5, 0], [5.6, -3.4, 0.2]]) {
    for (const dx of [-0.65, 0.65]) for (const dz of [-0.35, 0.35]) {
      place(new THREE.BoxGeometry(0.07, 2.2, 0.07), steel, [x + dx - lean * 1.08, 1.08, z + dz], [0, 0, lean]);
    }
    for (const y of [0.5, 1.2, 1.9]) {
      place(new THREE.BoxGeometry(1.45, 0.05, 0.8), rust, [x - lean * y, y, z], [0, 0, lean], 90);
    }
    obstacles.push({ x, z, r: 0.85 });
  }
  const crate = new RoundedBoxGeometry(0.5, 0.42, 0.5, 1, 0.02);
  for (const [x, y, z, rx, ry] of [[3.75, 0.74, -4.5, 0, 0.1], [4.3, 1.44, -4.5, 0, -0.2], [3.4, 0.2, -3.4, 0, 0.6],
    [4.5, 0.24, -2.9, 0.35, 1.1], [5.9, 0.2, -2.3, 0, 0.3], [3.7, 1.44, -4.45, 0, 0.3]]) {
    place(crate, crateMaterial, [x, y, z], [rx, ry, 0], 70);
    if (y < 0.4) obstacles.push({ x, z, r: 0.32 });
  }
  beam([3, 0.1, -3.9], [5, 1.75, -3.2]);
  beam([6.3, 0.12, -1.9], [4.6, 0.12, -2.1], steel);

  // --- Climb slabs (right) --------------------------------------------------
  for (const s of SLABS) {
    // Flat top at the exact terrain height, rough sides come from the edge rubble.
    place(new RoundedBoxGeometry(s.hx * 2, s.top + 0.1, s.hz * 2, 1, 0.025), concrete, [s.x, (s.top - 0.1) / 2, s.z], [0, 0, 0], 150);
    obstacles.push({ x: s.x, z: 0, r: s.hx });
  }
  for (const z of [-1.72, 1.72]) {
    place(new THREE.BoxGeometry(1.3, 0.05, 0.05), hazard, [-4.25, 0.24, z]);
    for (const x of [-3.4, -5.1]) block(x, z * 1.12, 0.45, 0.24, 0.35, x + z, { rebar: 1 });
  }

  // --- Scattered rubble -----------------------------------------------------
  block(-4.1, -3.9, 1.3, 0.9, 1, 0.4, { rebar: 4, tilt: 0.1 });
  block(-5.2, -4.3, 1, 0.6, 0.9, 1.1, { material: concreteDark });
  block(-3.3, -5.2, 0.7, 0.45, 0.6, 0.2, { rebar: 2 });
  block(-4.4, -3.8, 0.6, 0.4, 0.5, 0.8, { y: 1.0, tilt: 0.3, material: concreteDark });
  block(2.4, 4.8, 1.1, 0.55, 0.7, 1.4, { rebar: 3 });
  block(4.7, 3.9, 1.2, 0.8, 0.9, 0.5, { rebar: 3 });
  block(-7.2, 2.6, 1, 0.75, 0.9, 0.9, { rebar: 3, tilt: 0.08 });
  beam([-6.1, 0.1, -3.2], [-3.6, 1.15, -4.2]);
  beam([3.2, 0.12, 5.1], [5.2, 0.7, 3.6]);

  const pebbles = new THREE.InstancedMesh(new THREE.DodecahedronGeometry(0.05), concrete, 260);
  const matrix = new THREE.Matrix4(), rotation = new THREE.Quaternion(), size = new THREE.Vector3();
  for (let i = 0; i < pebbles.count; i += 1) {
    const angle = random(0, Math.PI * 2), distance = random(3.2, 7.5);
    rotation.setFromEuler(new THREE.Euler(random(0, 3), random(0, 3), 0));
    size.set(random(0.3, 1.5), random(0.3, 1), random(0.3, 1.5));
    matrix.compose(new THREE.Vector3(Math.cos(angle) * distance, 0.015, Math.sin(angle) * distance), rotation, size);
    pebbles.setMatrixAt(i, matrix);
  }
  pebbles.castShadow = pebbles.receiveShadow = true;
  root.add(pebbles);

  // --- Liftable debris ------------------------------------------------------
  const debris = new THREE.Mesh(brokenGeometry(DEBRIS_SIZE, DEBRIS_SIZE, DEBRIS_SIZE, 0.1), standard('#a7a19a', 0.02, 0.9, { flatShading: true }));
  debris.name = 'debris';
  debris.castShadow = debris.receiveShadow = true;
  const band = new THREE.Mesh(new THREE.BoxGeometry(DEBRIS_SIZE * 1.12, 0.03, DEBRIS_SIZE * 1.12), standard('#e2572b', 0.1, 0.6));
  debris.add(band);
  let fallSpeed = 0;

  // Everything a foot can bump into: { x, z, hx, hz, top }
  const debrisBox = { hx: 0.125, hz: 0.125 };
  const slabsAndDebris = [...SLABS, debrisBox];
  function barriers() {
    if (debris.parent !== scene) return SLABS; // the block is in the claw
    const { x, y, z } = debris.position;
    Object.assign(debrisBox, { x, z, top: y + 0.1 });
    return slabsAndDebris;
  }
  // Distance from a point to the footprint of a barrier, negative inside.
  const gapTo = (b, x, z) => Math.max(Math.abs(x - b.x) - b.hx, Math.abs(z - b.z) - b.hz);

  // --- Abstract heat signature ----------------------------------------------
  const heatMaterial = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false,
    uniforms: { level: { value: 0.2 }, time: { value: 0 } },
    vertexShader: `varying float vFacing;
      void main() {
        vec4 view = modelViewMatrix * vec4(position, 1.0);
        vFacing = abs(dot(normalize(normalMatrix * normal), normalize(-view.xyz)));
        gl_Position = projectionMatrix * view;
      }`,
    fragmentShader: `uniform float level; uniform float time; varying float vFacing;
      void main() {
        float heat = smoothstep(0.0, 1.0, vFacing) * (0.92 + 0.08 * sin(time * 2.4));
        vec3 color = mix(vec3(0.55, 0.05, 0.45), vec3(0.98, 0.28, 0.06), smoothstep(0.1, 0.55, heat));
        color = mix(color, vec3(1.0, 0.86, 0.32), smoothstep(0.55, 1.0, heat));
        gl_FragColor = vec4(color, level * (0.35 + 0.65 * heat));
      }`,
  });
  const heat = new THREE.Group();
  heat.name = 'heatTarget';
  heat.position.copy(target);
  heat.rotation.y = facing + 0.5;
  const part = (geometry, x, y, z, tilt = 0) => {
    const object = new THREE.Mesh(geometry, heatMaterial);
    object.position.set(x, y, z);
    object.rotation.set(0, tilt, Math.PI / 2);
    object.renderOrder = 5;
    heat.add(object);
  };
  part(new THREE.SphereGeometry(0.12, 20, 14), 0.52, 0.02, 0);
  part(new THREE.CapsuleGeometry(0.16, 0.36, 6, 18), 0.12, 0, 0);
  part(new THREE.CapsuleGeometry(0.075, 0.5, 6, 14), -0.48, -0.04, 0.09, 0.14);
  part(new THREE.CapsuleGeometry(0.075, 0.5, 6, 14), -0.48, -0.04, -0.09, -0.14);
  const glow = new THREE.Sprite(new THREE.SpriteMaterial({
    map: glowTexture(), color: '#ff5a1f', transparent: true, opacity: 0, depthTest: false, depthWrite: false,
  }));
  glow.scale.setScalar(3.2);
  heat.add(glow);
  const pulses = [0, 0.5].map((offset) => {
    const material = new THREE.MeshBasicMaterial({ color: '#ff6a2a', transparent: true, opacity: 0, depthTest: false, depthWrite: false });
    const object = new THREE.Mesh(new THREE.RingGeometry(0.96, 1, 64).rotateX(-Math.PI / 2), material);
    object.position.y = -0.17;
    heat.add(object);
    return { object, material, offset };
  });
  root.add(heat);

  // --- Mission zone highlight -----------------------------------------------
  const zoneMaterial = new THREE.MeshBasicMaterial({ color: '#f2b90c', transparent: true, opacity: 0, depthWrite: false });
  const zoneFill = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2), zoneMaterial.clone());
  const zone = new THREE.Group();
  zone.name = 'zoneHighlight';
  zone.position.y = 0.012;
  zone.add(zoneFill);
  const corners = [];
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    for (const [w, d] of [[0.6, 0.05], [0.05, 0.6]]) {
      const object = new THREE.Mesh(new THREE.PlaneGeometry(w, d).rotateX(-Math.PI / 2), zoneMaterial);
      zone.add(object);
      corners.push({ object, sx, sz, w, d });
    }
  }
  const zoneLight = new THREE.PointLight('#ffb52e', 0, 9, 1.6);
  zoneLight.position.y = 2.6;
  zone.add(zoneLight);
  root.add(zone);
  let activeZone = null;
  let zoneLevel = 0;

  // --- Dust -----------------------------------------------------------------
  const dustCount = 240;
  const dustPositions = new Float32Array(dustCount * 3);
  for (let i = 0; i < dustCount; i += 1) {
    dustPositions.set([random(-7, 7), random(0.1, 3.6), random(-7, 7)], i * 3);
  }
  const dustGeometry = new THREE.BufferGeometry();
  dustGeometry.setAttribute('position', new THREE.BufferAttribute(dustPositions, 3));
  const dustMaterial = new THREE.PointsMaterial({
    map: glowTexture(), size: 0.035, transparent: true, opacity: 0.4, depthWrite: false,
  });
  const dust = new THREE.Points(dustGeometry, dustMaterial);
  root.add(dust);

  const environment = {
    root, target, debris, obstacles, barriers,
    scanPoints: new Float32Array(scanPoints),

    heightAt(x, z) {
      let height = 0;
      for (const s of SLABS) {
        if (gapTo(s, x, z) <= 0) height = Math.max(height, s.top);
      }
      return height;
    },

    // Same as `heightAt` with ramps instead of edges, so nothing that follows it can jump.
    // `debrisShare` (0 to 1) fades in the loose debris block.
    softHeightAt(x, z, debrisShare = 0) {
      let height = 0;
      for (const b of barriers()) {
        const near = clamp(1 - (gapTo(b, x, z) - PAD_SPACE) / 0.3, 0, 1);
        height = Math.max(height, b.top * near * (b === debrisBox ? debrisShare : 1));
      }
      return height;
    },

    // Moves a landing point off slab edges and debris, so the whole pad finds level ground.
    placeFoot(point) {
      for (const b of barriers()) {
        const gap = gapTo(b, point.x, point.z);
        const stepOn = b !== debrisBox && gap < PAD_SPACE / 2;
        if (gap >= PAD_SPACE || (stepOn && gap <= 0)) continue;
        const shift = stepOn ? -gap - 0.02 : PAD_SPACE - gap;
        const dx = point.x - b.x, dz = point.z - b.z;
        if (Math.abs(dx) - b.hx > Math.abs(dz) - b.hz) point.x += Math.sign(dx) * shift;
        else point.z += (Math.sign(dz) || 1) * shift;
      }
      point.y = environment.heightAt(point.x, point.z);
    },

    resetDebris() {
      scene.attach(debris);
      debris.position.set(DEBRIS_HOME.x, DEBRIS_SIZE / 2, DEBRIS_HOME.z);
      debris.rotation.set(0, 0.3, 0);
      fallSpeed = 0;
    },

    setZone(id) {
      activeZone = id;
      if (!id) return;
      const { center, size: [w, d] } = ZONES[id];
      zone.position.x = center.x;
      zone.position.z = center.z;
      zoneFill.scale.set(w, 1, d);
      for (const c of corners) {
        c.object.position.set(c.sx * (w - c.w) / 2, 0, c.sz * (d - c.d) / 2);
      }
    },

    update(dt, state) {
      // Released debris drops to the ground and settles flat.
      if (debris.parent === scene) {
        const floorY = environment.heightAt(debris.position.x, debris.position.z) + DEBRIS_SIZE / 2;
        if (debris.position.y > floorY) {
          fallSpeed += 9.81 * dt;
          debris.position.y = Math.max(floorY, debris.position.y - fallSpeed * dt);
          debris.rotation.x *= 0.85;
          debris.rotation.z *= 0.85;
        } else {
          debris.position.y = floorY;
          debris.rotation.x = debris.rotation.z = fallSpeed = 0;
        }
      }

      const level = heatMaterial.uniforms.level;
      level.value = damp(level.value, state.sensors.thermal ? 1 : 0.2, 3, dt);
      const visible = (level.value - 0.2) / 0.8;
      heatMaterial.depthTest = visible < 0.15; // thermal imaging sees through the rubble
      heatMaterial.uniforms.time.value = state.time;
      glow.material.opacity = visible * (0.5 + 0.12 * Math.sin(state.time * 2.4));
      for (const pulse of pulses) {
        const t = (state.time * 0.45 + pulse.offset) % 1;
        pulse.object.scale.setScalar(0.4 + t * 1.5);
        pulse.material.opacity = visible * (1 - t) * 0.85;
      }

      zoneLevel = damp(zoneLevel, activeZone ? 1 : 0, 4, dt);
      zone.visible = zoneLevel > 0.01;
      zoneMaterial.opacity = zoneLevel * (0.75 + 0.2 * Math.sin(state.time * 3));
      zoneFill.material.opacity = zoneLevel * 0.07;
      zoneLight.intensity = zoneLevel * 14;

      dust.rotation.y = state.time * 0.008;
      dust.position.y = Math.sin(state.time * 0.15) * 0.15;
    },

    applyTheme(theme) {
      const dark = theme === 'dark';
      floorMaterial.color.set(dark ? '#3a3f44' : '#dfe2e3');
      gridMinor.color.set(dark ? '#8fa3b0' : '#4c565d');
      gridMajor.color.set(dark ? '#9db4c2' : '#3b454c');
      paint.color.set(dark ? '#f2b90c' : '#b98400');
      concrete.color.set(dark ? '#7d7f7e' : '#b9bab6');
      concreteDark.color.set(dark ? '#5d605f' : '#9a9c99');
      zoneMaterial.color.set(dark ? '#f2b90c' : '#a86f00');
      zoneFill.material.color.set(dark ? '#f2b90c' : '#a86f00');
      dustMaterial.color.set(dark ? '#d8c9a8' : '#7d6f55');
    },
  };
  environment.resetDebris();
  return environment;
}
