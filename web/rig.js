// rig.js -- shared three.js pieces: the GLB loader, the jointed robot, a stage with orbit controls.
// Scene units are cm and the scene is z-up, like the robot code.
import * as THREE from "three";
import { GLTFLoader } from "./vendor/addons/loaders/GLTFLoader.js";
import { OrbitControls } from "./vendor/addons/controls/OrbitControls.js";
import { C } from "./constants.js";
import { isLeft } from "./ik.js";
import { css } from "./ui.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const D2R = Math.PI / 180;
const M = C.model;

let modelPromise;
/** Loads assets/venom.glb once; returns { trunk, hip, femur, tibia }: arrays of {geometry, color}. */
export function loadModel() {
  modelPromise ??= new GLTFLoader().loadAsync("assets/venom.glb").then((gltf) => {
    const T = { trunk: [], hip: [], femur: [], tibia: [] };
    gltf.scene.traverse((o) => {
      if (!o.isMesh) return;
      const m = /^(trunk|hip|femur|tibia)__/.exec(o.name || o.parent?.name || "");
      if (m) T[m[1]].push({ geometry: o.geometry, color: o.material.color.clone() });
    });
    return T;
  });
  return modelPromise;
}

const edgeCache = new WeakMap();
const ORANGE = 0xe6e0d6, INK = 0xc9c5bd;
/** line = blueprint look (hidden-line wireframe in grey); solid = orange part with a fine dark outline. */
function addParts(group, parts, { line = false, opacity = 1, color = ORANGE } = {}) {
  for (const p of parts) {
    let edges = edgeCache.get(p.geometry);
    if (!edges) { edges = new THREE.EdgesGeometry(p.geometry, 28); edgeCache.set(p.geometry, edges); }
    let mat;
    if (line) {
      // fill with the stage colour so lines behind surfaces stay hidden, then draw the edges on top
      mat = new THREE.MeshBasicMaterial({ color: 0x151311, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
      if (opacity < 1) { mat.transparent = true; mat.opacity = 0.0; mat.depthWrite = false; }
    } else {
      mat = new THREE.MeshStandardMaterial({ color, emissive: 0x000000, roughness: 0.6, metalness: 0.0, flatShading: true });
    }
    group.add(new THREE.Mesh(p.geometry, mat));
    const lm = new THREE.LineBasicMaterial({ color: line ? INK : 0x1a1612, transparent: true, opacity: line ? 0.75 : 0.45 });
    group.add(new THREE.LineSegments(edges, lm));
  }
}

/** Four (or fewer) jointed legs on the trunk, mounted as in sim/venom_model.py. */
export function buildRobot(T, names, { trunkOpacity = 1, legColor = ORANGE } = {}) {
  const root = new THREE.Group(), trunk = new THREE.Group();
  root.add(trunk);
  addParts(trunk, T.trunk, { line: true, opacity: trunkOpacity });
  const legs = {};
  const footMat = new THREE.MeshStandardMaterial({ color: 0x1b1714, roughness: 0.4 });
  for (const n of names) {
    const m = M.legMount[n];
    const mount = new THREE.Group(); mount.position.set(m.hx_cm, m.hy_cm, 0); mount.rotation.z = m.yawDeg * D2R; trunk.add(mount);
    const hip = new THREE.Group(); mount.add(hip); addParts(hip, T.hip, { color: legColor });
    const femur = new THREE.Group(); femur.position.set(M.R1_cm, 0, -M.hipDrop_cm); hip.add(femur); addParts(femur, T.femur, { color: legColor });
    const tibia = new THREE.Group(); tibia.position.set(M.femur_cm, 0, 0); femur.add(tibia); addParts(tibia, T.tibia, { color: legColor });
    const foot = new THREE.Mesh(new THREE.SphereGeometry(M.footRadius_cm, 20, 14), footMat);
    foot.position.set(M.tibia_cm, 0, 0); tibia.add(foot);
    legs[n] = { mount, hip, femur, tibia, foot, left: isLeft(n) };
  }
  const v = new THREE.Vector3();
  const applyLeg = (L) => {
    L.hip.rotation.z = (L.left ? -1 : 1) * L.cur[0] * D2R;
    L.femur.rotation.y = -L.cur[1] * D2R;
    L.tibia.rotation.y = -L.cur[2] * D2R;
  };
  return {
    root, trunk, legs,
    /** yaw, femur, knee-bend in degrees (the angles getInverse gives, knee minus 90). Left legs turn about -z. */
    setAngles(n, yaw, femur, knee, snap = false) {
      const L = legs[n];
      L.goal = [yaw, femur, knee];
      if (snap || !L.cur) { L.cur = L.goal.slice(); applyLeg(L); }
    },
    /** Ease every leg toward its goal (frame-rate independent). Returns true while anything is still moving. */
    step(dt) {
      let moving = false; const k = 1 - Math.exp(-16 * dt);
      for (const n in legs) {
        const L = legs[n]; if (!L.cur) continue;
        let m = false;
        for (let j = 0; j < 3; j++) { const d = L.goal[j] - L.cur[j]; if (Math.abs(d) > 0.01) { L.cur[j] += d * k; m = true; } else L.cur[j] = L.goal[j]; }
        if (m) { applyLeg(L); moving = true; }
      }
      return moving;
    },
    footWorld(n, out = v) { root.updateMatrixWorld(true); return out.setFromMatrixPosition(legs[n].foot.matrixWorld); },
  };
}

/** Renderer + camera + orbit controls in element `el`; renders on demand (and every frame while `animate` returns true). */
export function makeStage(el, { camPos, target, fov = 38, size = 400, radius = 0 }) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2)); renderer.setClearColor(0x000000, 0);
  el.querySelector(".msg")?.remove();
  const cv = renderer.domElement;
  cv.tabIndex = 0; cv.setAttribute("role", "img"); cv.setAttribute("aria-label", "Interactive 3D view: drag to orbit, scroll or pinch to zoom, arrow keys to pan.");
  el.appendChild(cv);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(fov, 1, 1, 2000);
  camera.position.set(...camPos);
  const controls = new OrbitControls(camera, cv);
  controls.target.set(...target); controls.enableDamping = true; controls.dampingFactor = 0.09; controls.listenToKeyEvents(cv); controls.update();
  scene.add(new THREE.HemisphereLight(0xffffff, 0xc8c4d0, 1.9));
  const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(40, -50, 90); scene.add(sun);
  const fill = new THREE.DirectionalLight(0xffffff, 0.7); fill.position.set(-60, 40, 30); scene.add(fill);
  const rim = new THREE.DirectionalLight(0xffffff, 1.0); rim.position.set(30, 70, -20); scene.add(rim);
  const grid = new THREE.GridHelper(size, size / 5, 0x888888, 0x888888);
  grid.rotation.x = Math.PI / 2; grid.material.transparent = true; grid.material.opacity = 0.35; scene.add(grid);

  const api = { scene, camera, renderer, controls, grid, animate: null, tickers: [], dirty: true, visible: false, invalidate() { api.dirty = true; } };
  const resize = () => {
    const w = el.clientWidth, h = el.clientHeight;
    if (w && h) {
      renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); api.dirty = true;
      if (radius && !userMoved) {   // default framing: keep a sphere of `radius` cm fully in view for any stage shape
        const v = fov * Math.PI / 360, hh = Math.atan(Math.tan(v) * (w / h));
        const dist = radius / Math.sin(Math.min(v, hh));
        const dir = camera.position.clone().sub(controls.target).normalize();
        camera.position.copy(controls.target).addScaledVector(dir, dist); controls.update();
      }
    }
  };
  let userMoved = false;
  controls.addEventListener("start", () => (userMoved = true));
  new ResizeObserver(resize).observe(el); resize();
  controls.addEventListener("change", () => (api.dirty = true));
  new IntersectionObserver((e) => { api.visible = e[0].isIntersecting; if (api.visible) { api.dirty = true; last = performance.now(); } }).observe(el);
  matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => (api.dirty = true));
  let last = performance.now(), cost = 0, slow = 0, pr = Math.min(devicePixelRatio || 1, 2);
  (function loop(now) {
    requestAnimationFrame(loop);
    if (!api.visible) return;
    const dt = Math.min(0.05, (now - last) / 1000); last = now;
    let moving = api.animate ? api.animate(dt) : false;
    for (const t of api.tickers) if (t(dt)) moving = true;
    const damping = controls.update();
    if (api.dirty || moving || damping) {
      const t0 = performance.now(); renderer.render(scene, camera); api.dirty = false;
      // adaptive resolution: if frames get slow, render fewer pixels; recover when there is headroom
      cost = cost * 0.9 + (performance.now() - t0) * 0.1; if (dt > 0.03) slow++; else slow = Math.max(0, slow - 1);
      if (slow > 12 && pr > 1) { pr = Math.max(1, pr - 0.25); renderer.setPixelRatio(pr); resize(); slow = 0; }
    }
  })(last);
  return api;
}

export function label(text, color, scale = 4) {
  const c = document.createElement("canvas"); c.width = 128; c.height = 64;
  const g = c.getContext("2d"); g.font = "600 40px system-ui, sans-serif"; g.fillStyle = color; g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(text, 64, 34);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false, transparent: true }));
  s.scale.set(scale, scale / 2, 1); s.renderOrder = 10; return s;
}

export function lineObj(n, color, { opacity = 1, dashed = false, width = 1 } = {}) {
  const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(n * 3), 3));
  const m = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 1, gapSize: 0.8, transparent: opacity < 1, opacity }) : new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  const l = new THREE.Line(g, m); l.frustumCulled = false; return l;
}
export function setLine(line, pts) {
  const a = line.geometry.attributes.position;
  pts.forEach((p, i) => a.setXYZ(i, p[0], p[1], p[2])); a.needsUpdate = true;
  line.geometry.setDrawRange(0, pts.length); if (line.material.isLineDashedMaterial) line.computeLineDistances();
}
export function dot(color, r = 0.6, onTop = true) {
  const m = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 12), new THREE.MeshBasicMaterial({ color, depthTest: !onTop, transparent: onTop }));
  m.renderOrder = onTop ? 9 : 0; return m;
}
export const hex = (name) => new THREE.Color(css(name));
