// three.js stage: cyanotype work table, the arm in its printed colours, a translucent preview
// ("where the arm will go"), the measured pose when feedback is fitted, and table picking.
import * as THREE from "three";
import { OrbitControls } from "three/addons/OrbitControls.js";
import { STLLoader } from "three/addons/STLLoader.js";
import * as K from "./kinematics.js";

const COLORS = { stage: 0x14305a, minor: 0x2a4e80, major: 0x4a72a8, ring: 0xbfd4ee, preview: 0xf0a43a, blocked: 0xe5483f, measured: 0x3fc1a8 };

function frameMatrix(f) {
  const R = f.R, t = f.t;
  return new THREE.Matrix4().set(R[0], R[1], R[2], t[0], R[3], R[4], R[5], t[1], R[6], R[7], R[8], t[2], 0, 0, 0, 1);
}

export class Stage {
  constructor(canvas) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(COLORS.stage);
    this.scene.fog = new THREE.Fog(COLORS.stage, 900, 1900);

    this.camera = new THREE.PerspectiveCamera(32, 1, 5, 5000);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.minDistance = 250;
    this.controls.maxDistance = 1800;
    this.view("iso");

    this.scene.add(new THREE.HemisphereLight(0xdfe9f5, 0x1a2c48, 1.15));
    const key = new THREE.DirectionalLight(0xffffff, 1.9);
    key.position.set(380, -260, 620);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    Object.assign(key.shadow.camera, { left: -420, right: 420, top: 420, bottom: -420, near: 50, far: 1600 });
    key.shadow.bias = -0.0004;
    this.scene.add(key);
    const rim = new THREE.DirectionalLight(0x9fc2ff, 0.6);
    rim.position.set(-400, 300, 300);
    this.scene.add(rim);

    this.buildTable();
    this.arm = this.makeArmShell();
    this.preview = this.makeArmShell();
    this.measured = this.makeArmShell();
    this.preview.root.visible = false;
    this.measured.root.visible = false;
    this.scene.add(this.arm.root, this.preview.root, this.measured.root);

    this.targetMarker = this.makeTargetMarker();
    this.scene.add(this.targetMarker);

    this.raycaster = new THREE.Raycaster();
    this.onPick = null;
    canvas.addEventListener("pointerdown", (e) => { this.downAt = [e.clientX, e.clientY]; });
    canvas.addEventListener("pointerup", (e) => this.handlePick(e));
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement);
    this.resize();
    this.renderer.setAnimationLoop(() => { this.controls.update(); this.renderer.render(this.scene, this.camera); });
  }

  // ---------------------------------------------------------------- table, grid, reach rings
  buildTable() {
    const table = new THREE.Mesh(new THREE.PlaneGeometry(2400, 2400),
      new THREE.MeshStandardMaterial({ color: COLORS.stage, roughness: 1 }));
    table.position.z = -0.6;
    table.receiveShadow = true;
    this.scene.add(table);
    this.table = table;
    const shadow = new THREE.Mesh(new THREE.PlaneGeometry(2400, 2400), new THREE.ShadowMaterial({ opacity: 0.35 }));
    shadow.position.z = -0.4;
    shadow.receiveShadow = true;
    this.scene.add(shadow);

    const lines = (step, extent, color, opacity) => {
      const pts = [];
      for (let x = -extent; x <= extent; x += step) {
        pts.push(x, -extent, 0, x, extent, 0, -extent, x, 0, extent, x, 0);
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
      return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    };
    this.scene.add(lines(10, 400, COLORS.minor, 0.55), lines(50, 600, COLORS.major, 0.7));

    // reach of top-down grasps (J1 within +-90): the dashed annulus in front of the robot
    const ring = (r, a0, a1, dash) => {
      const pts = [];
      for (let i = 0; i <= 96; i++) { const a = a0 + (a1 - a0) * i / 96; pts.push(new THREE.Vector3(r * Math.cos(a), r * Math.sin(a), 0.3)); }
      const l = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineDashedMaterial({ color: COLORS.ring, dashSize: dash, gapSize: dash * 0.8, transparent: true, opacity: 0.9 }));
      l.computeLineDistances();
      return l;
    };
    const reach = new THREE.Group();
    reach.add(ring(101, -Math.PI / 2, Math.PI / 2, 6), ring(244, -Math.PI / 2, Math.PI / 2, 9));
    const fillShape = new THREE.Shape();
    fillShape.absarc(0, 0, 244, -Math.PI / 2, Math.PI / 2, false);
    fillShape.absarc(0, 0, 101, Math.PI / 2, -Math.PI / 2, true);
    const fill = new THREE.Mesh(new THREE.ShapeGeometry(fillShape, 64),
      new THREE.MeshBasicMaterial({ color: COLORS.ring, transparent: true, opacity: 0.06, depthWrite: false }));
    fill.position.z = 0.2;
    reach.add(fill);
    this.reach = reach;
    this.scene.add(reach);
  }

  makeArmShell() {
    const root = new THREE.Group();
    const links = Array.from({ length: 6 }, () => {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      root.add(g);
      return g;
    });
    return { root, links, anim: [] };
  }

  makeTargetMarker() {
    const g = new THREE.Group();
    const ringGeo = new THREE.RingGeometry(7, 9, 40);
    const m = new THREE.MeshBasicMaterial({ color: COLORS.preview, transparent: true, opacity: 0.95, depthTest: false });
    g.add(new THREE.Mesh(ringGeo, m));
    const cross = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-14, 0, 0), new THREE.Vector3(14, 0, 0), new THREE.Vector3(0, -14, 0), new THREE.Vector3(0, 14, 0)]);
    g.add(new THREE.LineSegments(cross, new THREE.LineBasicMaterial({ color: COLORS.preview, depthTest: false })));
    this.approachArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 40), 40, COLORS.preview, 10, 7);
    g.add(this.approachArrow);
    g.renderOrder = 10;
    g.visible = false;
    return g;
  }

  // ---------------------------------------------------------------- meshes
  // meshes/ holds the exact shapes and exists only on machines that have the original author's STL
  // files; meshes_public/ ships with the repository and shows those four parts as simplified solids.
  async load(bases = ["meshes/", "meshes_public/"]) {
    let base, res;
    for (base of bases) {
      res = await fetch(base + "manifest.json");
      if (res.ok) break;
    }
    if (!res.ok) throw new Error("mesh manifest not found");
    const manifest = await res.json();
    this.previewMats = [];
    this.grip = manifest.gripper;
    const G = this.grip;
    const TW = new THREE.Matrix4().set(G.R[0][0], G.R[0][1], G.R[0][2], G.origin[0], G.R[1][0], G.R[1][1], G.R[1][2], G.origin[1],
      G.R[2][0], G.R[2][1], G.R[2][2], G.origin[2], 0, 0, 0, 1);
    this.TW = TW;
    this.TWi = TW.clone().invert();
    const loader = new STLLoader();
    await Promise.all(manifest.meshes.map(async (m) => {
      const geo = loader.parse(await (await fetch(base + m.file)).arrayBuffer());
      geo.computeVertexNormals();
      const color = new THREE.Color().setRGB(m.color[0], m.color[1], m.color[2], THREE.SRGBColorSpace);
      const solid = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.58, metalness: 0.04 }));
      solid.castShadow = solid.receiveShadow = true;
      const ghostMat = new THREE.MeshBasicMaterial({ color: COLORS.preview, transparent: true, opacity: 0.22, depthWrite: false });
      this.previewMats.push(ghostMat);
      const measMat = new THREE.MeshBasicMaterial({ color: COLORS.measured, transparent: true, opacity: 0.25, depthWrite: false });
      for (const [shell, obj] of [[this.arm, solid], [this.preview, new THREE.Mesh(geo, ghostMat)], [this.measured, new THREE.Mesh(geo, measMat)]]) {
        if (m.link === 0 && shell !== this.arm) continue;
        if (m.anim) {
          const holder = new THREE.Group();
          holder.matrixAutoUpdate = false;
          holder.userData.anim = m.anim;
          holder.add(obj);
          shell.anim.push(holder);
          shell.links[m.link].add(holder);
        } else {
          shell.links[m.link].add(obj);
        }
      }
    }));
  }

  gripperMatrix(kind, j6) {
    const G = this.grip;
    const d = j6 - G.J6_ASSEMBLY;
    const po = (G.PSI_REF - G.J6_ASSEMBLY) * Math.PI / 180, pn = (G.PSI_REF - j6) * Math.PI / 180;
    const rz = (cx, cy, deg) => {
      const a = deg * Math.PI / 180;
      return new THREE.Matrix4().makeTranslation(cx, cy, 0).multiply(new THREE.Matrix4().makeRotationZ(a))
        .multiply(new THREE.Matrix4().makeTranslation(-cx, -cy, 0));
    };
    let L;
    switch (kind) {
      case "drive": L = rz(G.XG, G.GCD / 2, d); break;
      case "idler": L = rz(G.XG, -G.GCD / 2, -d); break;
      case "link_a": L = rz(G.LINK_FX, G.GCD / 2, d); break;
      case "link_b": L = rz(G.LINK_FX, -G.GCD / 2, -d); break;
      case "jaw_a": case "jaw_b": {
        const sy = kind === "jaw_a" ? 1 : -1;
        L = new THREE.Matrix4().makeTranslation(G.CRANK_L * (Math.sin(pn) - Math.sin(po)), sy * G.CRANK_L * (Math.cos(pn) - Math.cos(po)), 0);
        break;
      }
      default: L = new THREE.Matrix4();
    }
    return this.TW.clone().multiply(L).multiply(this.TWi);
  }

  pose(shell, q, j6) {
    const F = K.jointFrames(q);
    for (let i = 1; i < 6; i++) shell.links[i].matrix.copy(frameMatrix(F[i - 1]));
    shell.links[0].matrix.identity();
    shell.links.forEach((l) => { l.matrixWorldNeedsUpdate = true; });
    if (this.grip) for (const h of shell.anim) { h.matrix.copy(this.gripperMatrix(h.userData.anim, j6)); h.matrixWorldNeedsUpdate = true; }
  }

  setArm(q, j6) { this.pose(this.arm, q, j6); }
  // blocked: draw the preview red (the pose collides or cannot be reached safely)
  setPreview(q, j6, blocked = false) {
    this.preview.root.visible = !!q;
    if (!q) return;
    this.pose(this.preview, q, j6);
    for (const m of this.previewMats || []) m.color.setHex(blocked ? COLORS.blocked : COLORS.preview);
  }
  setMeasured(q, j6) {
    this.measured.root.visible = !!q;
    if (q) this.pose(this.measured, q, j6);
  }
  setTarget(p, a) {
    this.targetMarker.visible = !!p;
    if (!p) return;
    this.targetMarker.position.set(p[0], p[1], p[2]);
    const dir = new THREE.Vector3(...a).normalize();
    this.approachArrow.setDirection(dir);
    this.approachArrow.position.copy(dir.clone().multiplyScalar(-46));
  }

  // ---------------------------------------------------------------- camera / picking
  view(name) {
    const target = new THREE.Vector3(80, 0, 160);
    const pos = { iso: [760, -700, 560], front: [1050, 0, 220], top: [110, 0, 1250], side: [80, -1100, 220] }[name] || [760, -700, 560];
    this.camera.position.set(...pos);
    this.controls.target.copy(target);
    if (name === "top") this.camera.position.y = -1;   // keep the orbit stable
    this.controls.update();
  }

  resize() {
    const el = this.renderer.domElement.parentElement;
    const w = el.clientWidth, h = el.clientHeight;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(1, h);
    this.camera.updateProjectionMatrix();
  }

  handlePick(e) {
    if (!this.onPick || !this.downAt) return;
    if (Math.hypot(e.clientX - this.downAt[0], e.clientY - this.downAt[1]) > 4) return;   // was an orbit drag
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.camera);
    const hit = this.raycaster.intersectObject(this.table)[0];
    if (hit) this.onPick([hit.point.x, hit.point.y]);
  }
}
