// The 3D view. Geoms and colours come from the scene; the stage (ground, light, background) is
// the viewer's own. Body poses are set from the store at the playback time; nothing here does
// kinematics.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { Line2 } from 'three/examples/jsm/lines/Line2.js';
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import type { RunStore } from '../data/store';
import type { StopInfo } from '../core/stops';
import type { DecodedMesh, GeomJson } from '../format/types';
import { buildGround } from './ground';

export type ViewPreset = 'three-quarter' | 'front' | 'side' | 'top';
export type GeometryMode = 'visual' | 'collision';

export interface Layers {
  trail: boolean;
  path: boolean;
  tree: boolean;
  markers: boolean;
  geometry: GeometryMode;
}

export interface LayerAvailability {
  trail: boolean;
  path: boolean;
  tree: boolean;
  markers: boolean;
  collision: boolean;
}

// Directions from the scene centre to the camera (z up). The overview looks over the counter
// from above and in front, into the open shelf unit, so the arm stays in view during the whole
// cycle. The side view looks along the counter from its far end, into the shelves.
const PRESET_DIRS: Record<ViewPreset, THREE.Vector3> = {
  'three-quarter': new THREE.Vector3(0.45, -0.85, 0.7),
  front: new THREE.Vector3(0, -1, 0.22),
  side: new THREE.Vector3(1, -0.3, 0.32),
  top: new THREE.Vector3(0.0001, -0.0001, 1),
};
const PRESET_MARGIN: Record<ViewPreset, number> = { 'three-quarter': 0.92, front: 0.98, side: 0.98, top: 0.95 };

const INK = new THREE.Color('#2b3439');
const TRAIL_TAIL = new THREE.Color('#c9cfcf');
const PATH_COLOR = new THREE.Color('#1d5fd1');
const TREE_COLORS = [new THREE.Color('#58656d'), new THREE.Color('#3f7f86')];
const STOP_COLOR = new THREE.Color('#c8102e');
const COLLISION_COLOR = new THREE.Color('#1d5fd1');

interface Tween {
  fromPos: THREE.Vector3;
  toPos: THREE.Vector3;
  fromTarget: THREE.Vector3;
  toTarget: THREE.Vector3;
  start: number;
  duration: number;
}

export class Viewport {
  readonly renderer: THREE.WebGLRenderer;
  readonly camera: THREE.PerspectiveCamera;
  readonly controls: OrbitControls;
  private scene = new THREE.Scene();
  private root = new THREE.Group();
  private bodies: THREE.Group[] = [];
  private visualOnly: THREE.Object3D[] = [];
  private collisionOnly: THREE.Object3D[] = [];
  private itemMeshes: THREE.Mesh[] = [];
  private store: RunStore | null = null;
  private poses = new Float32Array(0);
  private key = new THREE.DirectionalLight(0xffffff, 2.5);
  private groundGroup: THREE.Group | null = null;
  private trail: Line2 | null = null;
  private trailMat: LineMaterial | null = null;
  private trailHead: THREE.Mesh | null = null;
  private trailRevision = -1;
  private trailCount = 0;
  private trailTimes: Float64Array = new Float64Array(0);
  private pathLine: Line2 | null = null;
  private treeLines: THREE.LineSegments | null = null;
  private markerGroup = new THREE.Group();
  private stopGroup = new THREE.Group();
  private stopsKey = '';
  private lineMaterials: LineMaterial[] = [];
  private tween: Tween | null = null;
  private needsRender = true;
  private resizeObserver: ResizeObserver;
  private sceneBox = new THREE.Box3();
  layers: Layers = { trail: true, path: true, tree: false, markers: true, geometry: 'visual' };
  availability: LayerAvailability = { trail: false, path: false, tree: false, markers: false, collision: false };

  constructor(
    private container: HTMLElement,
    private reducedMotion: () => boolean,
  ) {
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setClearColor(0x000000, 0);
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.NeutralToneMapping;
    renderer.toneMappingExposure = 1.0;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.domElement.setAttribute('aria-hidden', 'true');
    container.appendChild(renderer.domElement);
    this.renderer = renderer;

    this.camera = new THREE.PerspectiveCamera(32, 1, 0.02, 60);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.minDistance = 0.4;
    this.controls.maxDistance = 14;
    this.controls.maxPolarAngle = Math.PI * 0.495; // stay above the ground
    this.controls.addEventListener('change', () => (this.needsRender = true));
    this.controls.addEventListener('start', () => (this.tween = null));

    const pmrem = new THREE.PMREMGenerator(renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    pmrem.dispose();

    const hemi = new THREE.HemisphereLight(0xf2f4f5, 0xaeb3ab, 0.8);
    this.scene.add(hemi);
    this.key.castShadow = true;
    this.key.shadow.mapSize.set(2048, 2048);
    this.key.shadow.bias = -0.0004;
    this.key.shadow.normalBias = 0.012;
    this.key.shadow.radius = 3;
    this.scene.add(this.key, this.key.target);
    const fill = new THREE.DirectionalLight(0xe8eef5, 0.45);
    fill.position.set(-3, 2.5, 2);
    this.scene.add(fill);

    this.scene.add(this.root);
    this.root.add(this.markerGroup, this.stopGroup);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);
    this.resize();
  }

  // -------------------------------------------------------------------------------------------
  // Scene
  // -------------------------------------------------------------------------------------------

  setStore(store: RunStore): void {
    this.store = store;
    const sc = store.scene;
    this.poses = new Float32Array(sc.tracked.length * 7);
    const meshGeoms = sc.meshes.map((m) => meshGeometry(m));
    const materials = new Map<string, THREE.Material>();
    const collisionMat = new THREE.MeshStandardMaterial({
      color: COLLISION_COLOR,
      transparent: true,
      opacity: 0.38,
      roughness: 0.6,
      depthWrite: false,
    });
    let hasVisualOnly = false;
    let hasCollisionOnly = false;

    sc.bodies.forEach((body, bi) => {
      const g = new THREE.Group();
      g.name = body.name;
      setPose(g, body.pose);
      this.root.add(g);
      this.bodies[bi] = g;
    });

    for (const geom of sc.geoms) {
      const geometry = geom.type === 'mesh' ? meshGeoms[geom.mesh ?? 0] : primitiveGeometry(geom);
      if (!geometry) continue;
      const isCollision = geom.class === 'collision';
      const material = isCollision ? collisionMat : materialFor(geom, materials);
      const mesh = new THREE.Mesh(geometry, material);
      mesh.name = geom.name;
      mesh.position.set(geom.pos[0], geom.pos[1], geom.pos[2]);
      mesh.quaternion.set(geom.quat[1], geom.quat[2], geom.quat[3], geom.quat[0]);
      mesh.castShadow = !isCollision && geom.rgba[3] > 0.5;
      mesh.receiveShadow = !isCollision;
      if (geom.rgba[3] <= 0) mesh.visible = false;
      this.bodies[geom.body].add(mesh);
      if (geom.class === 'visual') {
        this.visualOnly.push(mesh);
        hasVisualOnly = true;
      }
      if (isCollision) {
        mesh.visible = false;
        mesh.renderOrder = 2;
        this.collisionOnly.push(mesh);
        hasCollisionOnly = true;
      }
      if (sc.bodies[geom.body].role === 'item') {
        mesh.userData.body = geom.body;
        this.itemMeshes.push(mesh);
      }
    }

    // Bounds for framing and the shadow camera: the exporter's swept bounds of the run.
    this.sceneBox.set(new THREE.Vector3(...sc.bounds.min), new THREE.Vector3(...sc.bounds.max));
    const groundZ = sc.ground?.z ?? sc.bounds.min[2];
    this.groundGroup = buildGround(this.sceneBox, groundZ);
    this.root.add(this.groundGroup);
    this.fitShadow(groundZ);

    this.availability = {
      trail: store.tool !== null,
      path: !!store.overlays.path,
      tree: !!store.overlays.tree,
      markers: store.targets.length > 0 || (store.tool !== null && store.events.some((e) => e.kind === 'grasp' || e.kind === 'release')),
      collision: hasVisualOnly && hasCollisionOnly,
    };
    this.buildOverlays();
    this.applyLayers();
    this.setView('three-quarter', false);
    this.needsRender = true;
  }

  private fitShadow(groundZ: number): void {
    const box = this.sceneBox.clone();
    box.min.z = Math.min(box.min.z, groundZ);
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const radius = size.length() / 2;
    const dir = new THREE.Vector3(0.45, -0.55, 1).normalize();
    this.key.position.copy(center).addScaledVector(dir, radius * 3);
    this.key.target.position.copy(center);
    const cam = this.key.shadow.camera;
    cam.left = -radius * 1.05;
    cam.right = radius * 1.05;
    cam.top = radius * 1.05;
    cam.bottom = -radius * 1.05;
    cam.near = radius * 0.5;
    cam.far = radius * 5.5;
    cam.updateProjectionMatrix();
  }

  private lineMaterial(color: THREE.Color, width: number, opts: Partial<{ vertexColors: boolean; dashed: boolean; opacity: number }> = {}): LineMaterial {
    const m = new LineMaterial({
      color: opts.vertexColors ? 0xffffff : color.getHex(),
      linewidth: width,
      vertexColors: opts.vertexColors ?? false,
      dashed: opts.dashed ?? false,
      dashSize: 0.025,
      gapSize: 0.018,
      transparent: (opts.opacity ?? 1) < 1,
      opacity: opts.opacity ?? 1,
      worldUnits: false,
    });
    const size = this.renderer.getSize(new THREE.Vector2());
    m.resolution.set(size.x, size.y);
    this.lineMaterials.push(m);
    return m;
  }

  private buildOverlays(): void {
    const store = this.store;
    if (!store) return;
    if (store.tool) {
      this.trailMat = this.lineMaterial(INK, 2.2, { vertexColors: true });
      const head = new THREE.Mesh(
        new THREE.SphereGeometry(0.009, 20, 12),
        new THREE.MeshStandardMaterial({ color: INK, roughness: 0.4 }),
      );
      this.trailHead = head;
      this.root.add(head);
    }
    const ov = store.overlays;
    if (ov.path) {
      const geo = new LineGeometry();
      geo.setPositions(Array.from(ov.path.points));
      const line = new Line2(geo, this.lineMaterial(PATH_COLOR, 2.4, { dashed: true }));
      line.computeLineDistances();
      this.pathLine = line;
      this.root.add(line);
      const wp = ov.path.waypoints;
      const dotGeo = new THREE.SphereGeometry(0.008, 16, 10);
      const dotMat = new THREE.MeshBasicMaterial({ color: PATH_COLOR });
      for (let i = 0; i < wp.length; i += 3) {
        const d = new THREE.Mesh(dotGeo, dotMat);
        d.position.set(wp[i], wp[i + 1], wp[i + 2]);
        line.add(d);
      }
    }
    if (ov.tree) {
      const seg = ov.tree.segments;
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(seg, 3));
      const colors = new Float32Array(seg.length);
      for (let s = 0; s < ov.tree.tree.length; s++) {
        const c = TREE_COLORS[Math.min(ov.tree.tree[s], TREE_COLORS.length - 1)];
        for (let k = 0; k < 2; k++) colors.set([c.r, c.g, c.b], (2 * s + k) * 3);
      }
      geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
      this.treeLines = new THREE.LineSegments(
        geo,
        new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.5 }),
      );
      this.root.add(this.treeLines);
    }
    this.buildMarkers();
  }

  private buildMarkers(): void {
    const store = this.store;
    if (!store) return;
    this.markerGroup.clear();
    const ringGeo = new THREE.TorusGeometry(0.035, 0.0035, 10, 48);
    for (const tg of store.targets) {
      const mat = new THREE.MeshStandardMaterial({ color: tg.kind === 'place' ? '#3f7f86' : INK, roughness: 0.5 });
      const ring = new THREE.Mesh(ringGeo, mat);
      setPose(ring, tg.pose);
      this.markerGroup.add(ring);
    }
    if (store.tool) {
      const dot = new THREE.SphereGeometry(0.012, 18, 12);
      const p = [0, 0, 0];
      for (const ev of store.events) {
        if (ev.kind !== 'grasp' && ev.kind !== 'release') continue;
        store.tool.sample(ev.t, p);
        const m = new THREE.Mesh(
          dot,
          new THREE.MeshStandardMaterial({ color: ev.kind === 'grasp' ? INK : '#3f7f86', roughness: 0.5 }),
        );
        m.position.set(p[0], p[1], p[2]);
        this.markerGroup.add(m);
      }
    }
  }

  /** Stop markers: where the stop was commanded, where the arm came to rest, and the path between. */
  setStops(stops: StopInfo[]): void {
    const store = this.store;
    const key = stops.map((s) => `${s.t0}:${s.tEnd}`).join('|');
    if (!store || !store.tool || key === this.stopsKey) return;
    this.stopsKey = key;
    this.stopGroup.clear();
    // Ring where the stop was commanded, dot where the arm came to rest. Both draw on top of the
    // geometry so a stop inside the item stack stays visible.
    const ringGeo = new THREE.TorusGeometry(0.045, 0.007, 10, 48);
    const dotGeo = new THREE.SphereGeometry(0.016, 18, 12);
    const mat = new THREE.MeshBasicMaterial({ color: STOP_COLOR, depthTest: false, depthWrite: false, transparent: true });
    const tool = store.tool;
    for (const s of stops) {
      const p = [0, 0, 0];
      tool.sample(s.t0, p);
      const ring = new THREE.Mesh(ringGeo, mat);
      ring.renderOrder = 10;
      ring.position.set(p[0], p[1], p[2]);
      this.stopGroup.add(ring);
      if (s.tEnd === null) continue;
      const pts: number[] = [...p];
      const i0 = tool.indexAtOrBefore(s.t0) + 1;
      for (let i = i0; i < tool.count && tool.times[i] < s.tEnd; i++) pts.push(tool.at(i, 0), tool.at(i, 1), tool.at(i, 2));
      const e = [0, 0, 0];
      tool.sample(s.tEnd, e);
      pts.push(...e);
      if (pts.length >= 6) {
        const geo = new LineGeometry();
        geo.setPositions(pts);
        this.stopGroup.add(new Line2(geo, this.lineMaterial(STOP_COLOR, 3.2)));
      }
      const dot = new THREE.Mesh(dotGeo, mat);
      dot.renderOrder = 10;
      dot.position.set(e[0], e[1], e[2]);
      this.stopGroup.add(dot);
    }
    this.needsRender = true;
  }

  setLayers(next: Partial<Layers>): void {
    this.layers = { ...this.layers, ...next };
    this.applyLayers();
  }

  private applyLayers(): void {
    const L = this.layers;
    const A = this.availability;
    const collision = A.collision && L.geometry === 'collision';
    for (const m of this.visualOnly) m.visible = !collision;
    for (const m of this.collisionOnly) m.visible = collision;
    if (this.trail) this.trail.visible = A.trail && L.trail;
    if (this.trailHead) this.trailHead.visible = A.trail && L.trail;
    if (this.pathLine) this.pathLine.visible = A.path && L.path;
    if (this.treeLines) this.treeLines.visible = A.tree && L.tree;
    this.markerGroup.visible = A.markers && L.markers;
    this.needsRender = true;
  }

  // -------------------------------------------------------------------------------------------
  // Per frame
  // -------------------------------------------------------------------------------------------

  update(t: number): void {
    const store = this.store;
    if (!store) return;
    if (store.posesAt(t, this.poses)) {
      const tracked = store.scene.tracked;
      for (let k = 0; k < tracked.length; k++) {
        const g = this.bodies[tracked[k]];
        const o = k * 7;
        g.position.set(this.poses[o], this.poses[o + 1], this.poses[o + 2]);
        g.quaternion.set(this.poses[o + 4], this.poses[o + 5], this.poses[o + 6], this.poses[o + 3]);
      }
    }
    this.updateTrail(t);
    this.needsRender = true;
  }

  private updateTrail(t: number): void {
    const store = this.store;
    const tool = store?.tool;
    if (!store || !tool || !this.trailMat || tool.count < 2) return;
    if (this.trailRevision !== store.revision) {
      // (Re)build the whole trail; colours fade from the tail to the head.
      this.trailRevision = store.revision;
      const n = tool.count;
      const pos = new Float32Array(n * 3);
      const col = new Float32Array(n * 3);
      const c = new THREE.Color();
      for (let i = 0; i < n; i++) {
        pos[3 * i] = tool.at(i, 0);
        pos[3 * i + 1] = tool.at(i, 1);
        pos[3 * i + 2] = tool.at(i, 2);
      }
      this.trailTimes = tool.times.slice(0, n);
      for (let i = 0; i < n; i++) {
        c.copy(TRAIL_TAIL).lerp(INK, Math.pow(i / Math.max(1, n - 1), 0.6));
        col.set([c.r, c.g, c.b], 3 * i);
      }
      if (this.trail) {
        this.trail.geometry.dispose();
        this.root.remove(this.trail);
      }
      const geo = new LineGeometry();
      geo.setPositions(pos);
      geo.setColors(col);
      this.trail = new Line2(geo, this.trailMat);
      this.trail.frustumCulled = false;
      this.trailCount = n;
      this.root.add(this.trail);
      this.applyLayers();
    }
    // Show the trail up to the playback time.
    let lo = 0;
    let hi = this.trailCount - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (this.trailTimes[mid] <= t) lo = mid;
      else hi = mid - 1;
    }
    if (this.trail) this.trail.geometry.instanceCount = Math.max(0, lo);
    if (this.trailHead) {
      const p = [0, 0, 0];
      tool.sample(t, p);
      this.trailHead.position.set(p[0], p[1], p[2]);
    }
  }

  // -------------------------------------------------------------------------------------------
  // Camera
  // -------------------------------------------------------------------------------------------

  /** Camera position that frames the box from direction `dir` (unit, target -> camera). */
  private framing(box: THREE.Box3, dir: THREE.Vector3, margin = 1.08): { pos: THREE.Vector3; target: THREE.Vector3 } {
    const target = box.getCenter(new THREE.Vector3());
    const d = dir.clone().normalize();
    const up = Math.abs(d.z) > 0.99 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(0, 0, 1);
    const right = new THREE.Vector3().crossVectors(up, d).normalize();
    const camUp = new THREE.Vector3().crossVectors(d, right).normalize();
    const vHalf = THREE.MathUtils.degToRad(this.camera.fov / 2);
    const hHalf = Math.atan(Math.tan(vHalf) * this.camera.aspect);
    let dist = 0;
    const corner = new THREE.Vector3();
    for (let i = 0; i < 8; i++) {
      corner.set(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z).sub(target);
      const x = Math.abs(corner.dot(right));
      const y = Math.abs(corner.dot(camUp));
      const z = corner.dot(d);
      dist = Math.max(dist, z + (x * margin) / Math.tan(hHalf), z + (y * margin) / Math.tan(vHalf));
    }
    return { pos: target.clone().addScaledVector(d, dist), target };
  }

  setView(preset: ViewPreset, animate = true): void {
    const box = this.sceneBox.isEmpty() ? new THREE.Box3(new THREE.Vector3(-1, -1, -1), new THREE.Vector3(1, 1, 1)) : this.sceneBox;
    const f = this.framing(box, PRESET_DIRS[preset], PRESET_MARGIN[preset]);
    this.moveCamera(f.pos, f.target, animate);
  }

  /** Frames the current camera direction around the whole scene. */
  fit(animate = true): void {
    const dir = this.camera.position.clone().sub(this.controls.target);
    if (dir.lengthSq() < 1e-9) dir.copy(PRESET_DIRS['three-quarter']);
    const f = this.framing(this.sceneBox, dir, 1.1);
    this.moveCamera(f.pos, f.target, animate);
  }

  private moveCamera(pos: THREE.Vector3, target: THREE.Vector3, animate: boolean): void {
    if (!animate || this.reducedMotion()) {
      this.tween = null;
      this.camera.position.copy(pos);
      this.controls.target.copy(target);
      this.controls.update();
      this.needsRender = true;
      return;
    }
    this.tween = {
      fromPos: this.camera.position.clone(),
      toPos: pos,
      fromTarget: this.controls.target.clone(),
      toTarget: target,
      start: performance.now(),
      duration: 650,
    };
  }

  // -------------------------------------------------------------------------------------------
  // Picking (item hover)
  // -------------------------------------------------------------------------------------------

  private raycaster = new THREE.Raycaster();

  /** Body index of the item under client point (x, y), or -1. */
  pickItem(clientX: number, clientY: number): number {
    if (!this.itemMeshes.length) return -1;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((clientX - rect.left) / rect.width) * 2 - 1, -((clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.camera);
    const hit = this.raycaster.intersectObjects(this.itemMeshes, false)[0];
    return hit ? (hit.object.userData.body as number) : -1;
  }

  // -------------------------------------------------------------------------------------------
  // Frame loop
  // -------------------------------------------------------------------------------------------

  requestRender(): void {
    this.needsRender = true;
  }

  /** Renders if anything changed. Returns true if a frame was drawn. */
  render(now: number): boolean {
    if (this.tween) {
      const tw = this.tween;
      const a = Math.min(1, (now - tw.start) / tw.duration);
      const e = a < 0.5 ? 4 * a * a * a : 1 - Math.pow(-2 * a + 2, 3) / 2;
      this.camera.position.lerpVectors(tw.fromPos, tw.toPos, e);
      this.controls.target.lerpVectors(tw.fromTarget, tw.toTarget, e);
      if (a >= 1) this.tween = null;
      this.needsRender = true;
    }
    const moved = this.controls.update();
    if (!this.needsRender && !moved) return false;
    this.needsRender = false;
    this.renderer.render(this.scene, this.camera);
    return true;
  }

  private resize(): void {
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    for (const m of this.lineMaterials) m.resolution.set(w, h);
    this.needsRender = true;
  }

  dispose(): void {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}

// ---------------------------------------------------------------------------------------------
// Geometry and materials
// ---------------------------------------------------------------------------------------------

function setPose(o: THREE.Object3D, p: ArrayLike<number>): void {
  o.position.set(p[0], p[1], p[2]);
  o.quaternion.set(p[4], p[5], p[6], p[3]);
}

function meshGeometry(m: DecodedMesh): THREE.BufferGeometry {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(m.positions, 3));
  g.setAttribute('normal', new THREE.BufferAttribute(m.normals, 3));
  g.setIndex(new THREE.BufferAttribute(m.indices, 1));
  g.computeBoundingSphere();
  return g;
}

/** MuJoCo primitives: sizes are half extents; capsules and cylinders run along local z. */
export function primitiveGeometry(g: GeomJson): THREE.BufferGeometry | null {
  const [a, b, c] = g.size;
  switch (g.type) {
    case 'box':
      return new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
    case 'sphere':
      return new THREE.SphereGeometry(a, 40, 24);
    case 'ellipsoid':
      return new THREE.SphereGeometry(1, 40, 24).scale(a, b, c);
    case 'capsule':
      return new THREE.CapsuleGeometry(a, 2 * b, 10, 28).rotateX(Math.PI / 2);
    case 'cylinder':
      return new THREE.CylinderGeometry(a, a, 2 * b, 48).rotateX(Math.PI / 2);
    default:
      return null;
  }
}

function materialFor(g: GeomJson, cache: Map<string, THREE.Material>): THREE.Material {
  const key = `${g.rgba.join(',')}|${g.shininess}|${g.specular}`;
  const hit = cache.get(key);
  if (hit) return hit;
  const color = new THREE.Color().setRGB(g.rgba[0], g.rgba[1], g.rgba[2], THREE.SRGBColorSpace);
  // MuJoCo's shininess (0..1, higher is glossier) mapped to roughness; no metalness is assumed.
  const roughness = THREE.MathUtils.clamp(0.82 - 0.55 * g.shininess * (0.5 + g.specular), 0.3, 0.9);
  const m = new THREE.MeshStandardMaterial({
    color,
    roughness,
    metalness: 0.05,
    transparent: g.rgba[3] < 1,
    opacity: g.rgba[3],
  });
  cache.set(key, m);
  return m;
}
