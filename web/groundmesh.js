// groundmesh.js -- the displaced, height-shaded ground grid shared by the play page and the terrain page.
import * as THREE from "three";

const X0 = -260, X1 = 760, Y0 = -300, Y1 = 300, CELL = 2.5;
const LOW = new THREE.Color(0x9aa3ad), HIGH = new THREE.Color(0xff9a50), tmp = new THREE.Color();

export function makeGround(sim, stage) {
  const c = document.createElement("canvas"); c.width = c.height = 64; const g = c.getContext("2d");
  g.fillStyle = "#3b3631"; g.fillRect(0, 0, 64, 64); g.fillStyle = "#4a443e"; g.fillRect(0, 0, 32, 32); g.fillRect(32, 32, 32, 32);
  const tex = new THREE.CanvasTexture(c); tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4;
  tex.repeat.set((X1 - X0) / 40, (Y1 - Y0) / 40);                       // 20 cm squares
  const geo = new THREE.PlaneGeometry(X1 - X0, Y1 - Y0, Math.round((X1 - X0) / CELL), Math.round((Y1 - Y0) / CELL));
  geo.translate((X0 + X1) / 2, (Y0 + Y1) / 2, 0);
  geo.setAttribute("color", new THREE.BufferAttribute(new Float32Array(geo.attributes.position.count * 3), 3));
  const ground = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ map: tex, roughness: 0.95, metalness: 0, flatShading: true, vertexColors: true }));
  ground.frustumCulled = false; stage.scene.add(ground);
  const rim = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.PlaneGeometry(X1 - X0, Y1 - Y0)), new THREE.LineBasicMaterial({ color: 0xff6a22, transparent: true, opacity: 0.35 }));
  rim.position.set((X0 + X1) / 2, (Y0 + Y1) / 2, 0.05); stage.scene.add(rim);
  /** Rebuild heights and the height shading (cool low, warm high, alternating contour bands) for sim.terrain / sim.tParam. */
  return function build() {
    const p = geo.attributes.position, col = geo.attributes.color, kind = sim.terrain, prm = sim.tParam;
    const band = kind === "slope" ? 5 : kind === "stairs" ? prm : kind === "hill" ? 3 : 1.5;
    const top = kind === "slope" ? Math.tan(prm * Math.PI / 180) * 170 : kind === "stairs" ? prm * 8 : kind === "hill" ? 40 : Math.max(prm, 1);
    for (let i = 0; i < p.count; i++) {
      const h = sim.height(p.getX(i), p.getY(i)); p.setZ(i, h);
      if (kind === "flat") { col.setXYZ(i, 1, 1, 1); continue; }
      tmp.copy(LOW).lerp(HIGH, Math.min(1, h / top));
      const k = 0.6 + 0.4 * ((Math.floor((h + 1e-3) / band)) & 1);
      col.setXYZ(i, tmp.r * k * 1.7, tmp.g * k * 1.7, tmp.b * k * 1.7);
    }
    p.needsUpdate = true; col.needsUpdate = true; geo.computeVertexNormals(); stage.invalidate();
  };
}
