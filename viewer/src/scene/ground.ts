// The stage floor: a matte surface that fades into the page background, with a faint 0.25 m
// grid for scale. It takes the scene's ground height but none of the model's floor texture.

import * as THREE from 'three';

const GROUND = '#dcdfda';
const GRID_MINOR = 'rgba(48, 58, 62, 0.07)';
const GRID_MAJOR = 'rgba(48, 58, 62, 0.13)';

function gridTexture(size: number, metres: number): THREE.CanvasTexture {
  const px = 2048;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = px;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = GROUND;
  ctx.fillRect(0, 0, px, px);
  const perMetre = px / size;
  const draw = (step: number, style: string, width: number) => {
    ctx.strokeStyle = style;
    ctx.lineWidth = width;
    ctx.beginPath();
    const n = Math.ceil(size / step / 2);
    for (let i = -n; i <= n; i++) {
      const p = px / 2 + i * step * perMetre;
      ctx.moveTo(p, 0);
      ctx.lineTo(p, px);
      ctx.moveTo(0, p);
      ctx.lineTo(px, p);
    }
    ctx.stroke();
  };
  draw(metres / 4, GRID_MINOR, 1.5);
  draw(metres, GRID_MAJOR, 2);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function fadeTexture(): THREE.CanvasTexture {
  const px = 512;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = px;
  const ctx = canvas.getContext('2d')!;
  const g = ctx.createRadialGradient(px / 2, px / 2, 0, px / 2, px / 2, px / 2);
  g.addColorStop(0, '#ffffff');
  g.addColorStop(0.42, '#ffffff');
  g.addColorStop(0.78, '#5a5a5a');
  g.addColorStop(1, '#000000');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, px, px);
  return new THREE.CanvasTexture(canvas);
}

export function buildGround(sceneBox: THREE.Box3, z: number): THREE.Group {
  const center = sceneBox.getCenter(new THREE.Vector3());
  const extent = Math.max(sceneBox.max.x - sceneBox.min.x, sceneBox.max.y - sceneBox.min.y, 1);
  const size = Math.ceil(extent * 4);
  const group = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({
    map: gridTexture(size, 1),
    alphaMap: fadeTexture(),
    transparent: true,
    roughness: 0.96,
    metalness: 0,
    envMapIntensity: 0.4,
  });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(size, size), mat);
  plane.position.set(Math.round(center.x), Math.round(center.y), z);
  plane.receiveShadow = true;
  plane.renderOrder = -1;
  group.add(plane);
  return group;
}
