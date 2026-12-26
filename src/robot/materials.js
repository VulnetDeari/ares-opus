// Shared robot materials, procedural textures and small mesh helpers.
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

const YELLOW = '#f2b90c';
const INK = '#15171a';

function canvasTexture(width, height, draw) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext('2d'), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 4;
  return texture;
}

export function hazardTexture(repeatX = 1, repeatY = 1) {
  const texture = canvasTexture(128, 128, (ctx, w, h) => {
    ctx.fillStyle = YELLOW;
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = INK;
    for (const x of [-w, 0, w]) {
      ctx.beginPath();
      ctx.moveTo(x, h);
      ctx.lineTo(x + w / 2, h);
      ctx.lineTo(x + w * 1.5, 0);
      ctx.lineTo(x + w, 0);
      ctx.fill();
    }
  });
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(repeatX, repeatY);
  return texture;
}

export function labelTexture(title, subtitle) {
  return canvasTexture(1024, 192, (ctx, w, h) => {
    ctx.fillStyle = YELLOW;
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = INK;
    ctx.textBaseline = 'middle';
    ctx.font = '800 118px "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif';
    ctx.fillText(title, 36, h / 2 + 6, 690);
    ctx.font = '700 38px "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif';
    subtitle.forEach((line, i) => ctx.fillText(line, 760, h / 2 + (i - 0.5) * 48, 240));
  });
}

// Soft round sprite shared by all glows and the dust.
let glow = null;
export function glowTexture() {
  glow ??= canvasTexture(128, 128, (ctx, w) => {
    const gradient = ctx.createRadialGradient(w / 2, w / 2, 0, w / 2, w / 2, w / 2);
    gradient.addColorStop(0, 'rgba(255,255,255,1)');
    gradient.addColorStop(0.35, 'rgba(255,255,255,0.45)');
    gradient.addColorStop(1, 'rgba(255,255,255,0)');
    ctx.fillStyle = gradient;
    ctx.fillRect(0, 0, w, w);
  });
  return glow;
}

export const standard = (color, metalness, roughness, extra) =>
  new THREE.MeshStandardMaterial({ color, metalness, roughness, ...extra });

export function createMaterials() {
  const led = () => standard('#0a0c0e', 0.1, 0.4, { emissive: '#ffffff', emissiveIntensity: 0 });

  const materials = {
    armor: standard('#7d868d', 0.45, 0.44),
    armorDark: standard('#3b4247', 0.5, 0.5),
    yellow: standard(YELLOW, 0.15, 0.48),
    hazard: standard('#ffffff', 0.1, 0.55, { map: hazardTexture(6, 1) }),
    hazardShort: standard('#ffffff', 0.1, 0.55, { map: hazardTexture(2, 1) }),
    steel: standard('#b4bcc2', 0.92, 0.26),
    joint: standard('#6c757c', 0.85, 0.36),
    rubber: standard('#17191b', 0.05, 0.92),
    glass: standard('#0b1a24', 0.9, 0.08),
    thermalGlass: standard('#4a160a', 0.8, 0.12),
    statusLed: led(), // chassis status strips
    faultLed: led(), // knee LED of the fault leg
    lampLed: led(), // search light lens
  };

  return {
    ...materials,
    setWireframe(enabled) {
      for (const material of Object.values(materials)) material.wireframe = enabled;
    },
  };
}

export function mesh(geometry, material, x = 0, y = 0, z = 0) {
  const object = new THREE.Mesh(geometry, material);
  object.position.set(x, y, z);
  object.castShadow = true;
  object.receiveShadow = true;
  return object;
}

export function box(w, h, d, material, x, y, z, radius = 0.012) {
  const object = mesh(new RoundedBoxGeometry(w, h, d, radius > 0.02 ? 2 : 1, radius), material, x, y, z);
  object.castShadow = Math.max(w, h, d) > 0.15; // small trim adds cost but no visible shadow
  return object;
}

// Cylinder along the given axis ('x' | 'y' | 'z').
export function cylinder(radius, length, material, axis = 'y', segments = 16, radiusEnd = radius) {
  const geometry = new THREE.CylinderGeometry(radiusEnd, radius, length, segments);
  if (axis === 'x') geometry.rotateZ(-Math.PI / 2);
  if (axis === 'z') geometry.rotateX(Math.PI / 2);
  const object = mesh(geometry, material);
  object.castShadow = length > 0.15 || radius > 0.06;
  return object;
}

export function group(name, ...children) {
  const object = new THREE.Group();
  object.name = name;
  if (children.length) object.add(...children);
  return object;
}

// Hydraulic piston in the XY plane of its parent. `update` spans it between two anchors.
export function createPiston(materials, barrelLength, rodLength, radius = 0.02) {
  const barrel = cylinder(radius, barrelLength, materials.armorDark, 'x', 12);
  barrel.position.x = barrelLength / 2;
  const collar = cylinder(radius * 1.25, 0.025, materials.yellow, 'x', 12);
  collar.position.x = barrelLength;
  const rod = cylinder(radius * 0.55, rodLength, materials.steel, 'x', 10);
  const object = group('piston', barrel, collar, rod);
  return {
    object,
    update(ax, ay, bx, by) {
      object.position.x = ax;
      object.position.y = ay;
      object.rotation.z = Math.atan2(by - ay, bx - ax);
      rod.position.x = Math.hypot(bx - ax, by - ay) - rodLength / 2;
    },
  };
}
