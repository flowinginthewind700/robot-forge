// The 3D stage: renderer, lights, the robot's shells, the reference ghost,
// mass balls and the tracking-error trace. Poses arrive as link frames
// (P, R, and an optional per-link stretch A); every drawn part is placed by
// link frame * warp piece * its own offset inside the link.

import * as THREE from '../vendor/three.module.min.js';
import * as Warp from './skinwarp.js';
import { asI16, asU16, asF32, decodeBytes } from './kinematics.js';

const DEG = 57.2958;

export class Stage {
  // state: the page state object (model, mode, scales, rr, showMass, ...);
  // token: reads a CSS custom property of the current look.
  constructor(canvas, state, token) {
    this.canvas = canvas;
    this.S = state;
    this.token = token;
    this.parts = null;
    this.balls = [];
    this.bodyM = [];
    this.bodyA = [];
    this.skinSt = null;
    this.traceState = null;
  }

  init() {
    const r = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true });
    r.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.outputEncoding = THREE.sRGBEncoding;
    this.renderer = r;
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(35, 1, 0.05, 200);
    // The simulator is z-up; the scene is y-up.
    this.world = new THREE.Group();
    this.world.rotation.x = -Math.PI / 2;
    this.scene.add(this.world);
    this.floorMat = new THREE.MeshStandardMaterial({ roughness: 0.45, metalness: 0, envMapIntensity: 0 });
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(240, 240), this.floorMat);
    floor.receiveShadow = true;
    // The plane is XY by default; world's -90deg X rotation lays it flat.
    this.world.add(floor);
    this.hemi = new THREE.HemisphereLight(0xffffff, 0xd9dde3, 0.42);
    this.scene.add(this.hemi);
    const sunAz = 0.7 - 50 * Math.PI / 180, rimAz = sunAz + 150 * Math.PI / 180;
    const e50 = 50 * Math.PI / 180, e58 = 58 * Math.PI / 180;
    this.sunDir = [Math.cos(e50) * Math.sin(sunAz), Math.sin(e50), Math.cos(e50) * Math.cos(sunAz)];
    this.rimDir = [Math.cos(e58) * Math.sin(rimAz), Math.sin(e58), Math.cos(e58) * Math.cos(rimAz)];
    this.rim = new THREE.DirectionalLight(0xffffff, 0.22);
    this.scene.add(this.rim, this.rim.target);
    this.sun = new THREE.DirectionalLight(0xfffaf2, 0.58);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    const sc = this.sun.shadow.camera;
    sc.left = -2.5; sc.right = 2.5; sc.top = 2.5; sc.bottom = -2.5; sc.near = 0.5; sc.far = 20;
    this.sun.shadow.bias = -0.0005;
    this.sun.shadow.radius = 5;
    this.scene.add(this.sun, this.sun.target);
    this.robot = new THREE.Group();
    this.world.add(this.robot);
    this.makeEnvironment();
    this.applyTheme();
    this.resize();
  }

  // Reflections: a pale gradient dome, one bright panel overhead, two strips
  // at the sides, baked into an environment map.
  makeEnvironment() {
    try {
      const s = new THREE.Scene();
      const geo = new THREE.SphereGeometry(30, 32, 16);
      const pos = geo.attributes.position, col = [];
      for (let i = 0; i < pos.count; i++) {
        const t = 0.5 + pos.getY(i) / 60, v = 0.55 + 0.4 * t;
        col.push(v, v, v * 1.02);
      }
      geo.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
      s.add(new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide })));
      const lamp = new THREE.MeshBasicMaterial({ color: new THREE.Color().setRGB(3.2, 3.2, 3.2) });
      const top = new THREE.Mesh(new THREE.BoxGeometry(14, 0.2, 14), lamp);
      top.position.set(0, 12, 0);
      s.add(top);
      for (const sx of [-1, 1]) {
        const strip = new THREE.Mesh(new THREE.BoxGeometry(0.2, 5, 16), lamp);
        strip.position.set(12 * sx, 4, 0);
        s.add(strip);
      }
      const pm = new THREE.PMREMGenerator(this.renderer);
      this.scene.environment = pm.fromScene(s, 0.03).texture;
      pm.dispose();
    } catch (e) { /* lights alone still give the picture */ }
  }

  applyTheme() {
    if (!this.scene) return;
    const tok = this.token;
    const stage = tok('--stage') || '#f3f5f8', gridTok = tok('--grid');
    this.scene.background = new THREE.Color(stage);
    this.scene.fog = new THREE.Fog(new THREE.Color(stage), 14, 46);
    this.floorMat.color = new THREE.Color(tok('--floor') || '#fdffff').convertSRGBToLinear();
    if (this.grid) { this.scene.remove(this.grid); this.grid = null; }
    const arcade = document.documentElement.getAttribute('data-skin') === 'arcade';
    if (!this.ring) {
      this.ring = new THREE.Group();
      this.ring.add(new THREE.Mesh(new THREE.RingGeometry(0.62, 0.66, 96), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.9 })));
      this.ring.add(new THREE.Mesh(new THREE.RingGeometry(0.74, 0.75, 96), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.45 })));
      this.ring.add(new THREE.Mesh(new THREE.CircleGeometry(0.62, 64), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.06 })));
      this.ring.position.z = 0.004;
      this.world.add(this.ring);
    }
    this.ring.visible = arcade;
    for (const m of this.ring.children) m.material.color = new THREE.Color(tok('--hl') || '#ffb300');
    if (!this.hall) {
      this.hall = new THREE.Group();
      const lane = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.8, depthWrite: false });
      const strip = (w, l, x, z, turn) => {
        const m = new THREE.Mesh(new THREE.PlaneGeometry(w, l), lane);
        m.rotation.x = -Math.PI / 2;
        if (turn) m.rotation.z = Math.PI / 2;
        m.position.set(x, 0.003, z);
        this.hall.add(m);
      };
      for (let q = -10; q <= 10; q++) strip(0.022, 240, 1.6 + 3.2 * q, 0, false);
      for (let q = -6; q <= 6; q++) strip(0.022, 240, 0, 4.8 + 9.6 * q, true);
      this.hall.lane = lane;
      this.hall.roof = new THREE.GridHelper(180, 60, 0xffffff, 0xffffff);
      this.hall.roof.position.y = 5.2;
      this.hall.roof.material.transparent = true;
      this.hall.roof.material.opacity = 0.9;
      this.hall.add(this.hall.roof);
      this.scene.add(this.hall);
    }
    this.hall.visible = arcade;
    if (arcade) {
      this.hall.lane.color = new THREE.Color(tok('--lane') || '#efe2c6');
      this.hall.roof.material.color = new THREE.Color(tok('--roof') || '#d9a94a');
      this.scene.fog = new THREE.Fog(new THREE.Color(stage), 7, 40);
    }
    if (this.sun) {
      this.sun.color.set(arcade ? 0xffe0b0 : 0xfffaf2);
      this.sun.intensity = arcade ? 0.95 : 0.58;
      this.hemi.color.set(arcade ? 0xffe9cc : 0xffffff);
      this.hemi.groundColor.set(arcade ? 0x2a241c : 0xd9dde3);
      this.hemi.intensity = arcade ? 0.2 : 0.42;
      this.rim.color.set(arcade ? 0xffd9a0 : 0xffffff);
      this.rim.intensity = arcade ? 0.5 : 0.22;
    }
    if (arcade || !gridTok || gridTok === 'none') return;
    this.grid = new THREE.GridHelper(80, 80, new THREE.Color(gridTok), new THREE.Color(gridTok));
    this.grid.position.y = 0.002;
    this.grid.material.transparent = true;
    this.grid.material.opacity = 0.55;
    this.scene.add(this.grid);
  }

  // The robot stands in the free band between the panels, not in the middle
  // of the window; on short screens the picture is fitted between top bar
  // and dock so the feet stay visible.
  resize() {
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    const side = document.querySelector('.side'), rail = document.getElementById('parts');
    const wide = window.innerWidth > 900;
    const ox = wide && side && rail ? Math.round((side.offsetWidth - rail.offsetWidth) / 2) : 0;
    const oy = wide ? 34 : 0;
    const dock = document.querySelector('.dock'), top = document.querySelector('.ui.top');
    if (wide && dock && top && dock.offsetParent) {
      const r = c.getBoundingClientRect();
      const y0 = top.getBoundingClientRect().bottom - r.top, y1 = dock.getBoundingClientRect().top - r.top;
      const band = y1 - y0, vh = Math.min(h, band * 1.45);
      if (band > 120 && vh < h - 1) {
        const cy = (y0 + y1) / 2 + 0.06 * band;
        this.camera.aspect = w / vh;
        this.camera.setViewOffset(w, vh, ox, Math.round(vh / 2 - cy), w, h);
        this.camera.updateProjectionMatrix();
        return;
      }
    }
    if (ox || oy) this.camera.setViewOffset(w, h, ox, oy, w, h);
    else this.camera.clearViewOffset();
    this.camera.updateProjectionMatrix();
  }

  buildRobot(model) {
    while (this.robot.children.length) this.robot.remove(this.robot.children[0]);
    const geos = model.meshes.map((m) => {
      const g = new THREE.BufferGeometry();
      if (m.q) {
        // Positions quantised into the mesh box, normals as signed bytes.
        const q = asI16(m.q), pos = new Float32Array(q.length);
        for (let k = 0; k < q.length; k++) pos[k] = m.lo[k % 3] + (q[k] + 32768) / 65535 * m.ext[k % 3];
        const bin = decodeBytes(m.n), nrm = new Float32Array(bin.length);
        for (let k = 0; k < bin.length; k++) { const v = bin[k]; nrm[k] = (v > 127 ? v - 256 : v) / 127; }
        g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
        g.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
        if (m.wide) g.setIndex(new THREE.BufferAttribute(new Uint32Array(decodeBytes(m.f).buffer), 1));
        else g.setIndex(new THREE.BufferAttribute(asU16(m.f), 1));
        return g;
      }
      g.setAttribute('position', new THREE.BufferAttribute(asF32(m.v), 3));
      g.setIndex(new THREE.BufferAttribute(asU16(m.f), 1));
      g.computeVertexNormals();
      return g;
    });
    this.parts = model.geoms.map((ge) => {
      const mesh = new THREE.Mesh(geos[ge.mesh], this.partMaterial(ge.rgba));
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = true;
      mesh.frustumCulled = false;
      const local = new THREE.Matrix4().compose(
        new THREE.Vector3(ge.pos[0], ge.pos[1], ge.pos[2]),
        new THREE.Quaternion(ge.quat[1], ge.quat[2], ge.quat[3], ge.quat[0]),
        new THREE.Vector3(1, 1, 1));
      this.robot.add(mesh);
      geos[ge.mesh].computeBoundingBox();
      const bb = geos[ge.mesh].boundingBox;
      return { mesh, body: ge.body, local, geo0: geos[ge.mesh], own: null, pre: null, sk: null, lit: false, diag: bb.max.distanceTo(bb.min) };
    });
    this.skinSt = null;
    this.S.skinReady = false;
    this.S.shapeKey = null;
    if (this.ghost) this.world.remove(this.ghost);
    this.ghost = new THREE.Group();
    this.ghost.visible = false;
    this.world.add(this.ghost);
    const ghostMat = new THREE.MeshBasicMaterial({ color: 0x1f8fd6, transparent: true, opacity: 0.24, depthWrite: false });
    this.ghostParts = model.geoms.map((ge, i) => {
      const gmesh = new THREE.Mesh(geos[ge.mesh], ghostMat);
      gmesh.matrixAutoUpdate = false;
      gmesh.frustumCulled = false;
      gmesh.renderOrder = 2;
      this.ghost.add(gmesh);
      return { mesh: gmesh, body: ge.body, local: this.parts[i].local };
    });
    this.ghostM = model.bodies.map(() => new THREE.Matrix4());
    const ball = new THREE.SphereGeometry(1, 20, 14);
    const ballMat = new THREE.MeshStandardMaterial({ color: new THREE.Color(this.token('--accent') || '#0b6e8f'), roughness: 0.4, metalness: 0.1 });
    this.balls = [];
    model.bodies.forEach((b, i) => {
      if (b.mass < 0.05) return;
      const m = new THREE.Mesh(ball, ballMat);
      m.visible = false;
      this.robot.add(m);
      this.balls.push({ mesh: m, body: i });
    });
    this.bodyM = model.bodies.map(() => new THREE.Matrix4());
    this.bodyA = model.bodies.map(() => null);
    this.setMassView(this.S.showMass);
  }

  // Four surface classes by the model colour: dark metal, grey metal, white
  // shell, coloured shell. Whites are held below full brightness.
  partMaterial(c) {
    let r = c[0], g = c[1], b = c[2];
    const mx = Math.max(r, g, b), mn = Math.min(r, g, b);
    const sat = mx > 0 ? (mx - mn) / mx : 0;
    const p = sat > 0.25 && mx > 0.2 ? [0.25, 0.36, 0.3] : mx < 0.3 ? [0.55, 0.42, 0.15] : mx > 0.8 ? [0, 0.32, 0.45] : [0.92, 0.30, 0];
    if (mx > 0.72) { const k = 0.72 / mx; r *= k; g *= k; b *= k; }
    const col = new THREE.Color(r, g, b).convertSRGBToLinear();
    return new THREE.MeshPhysicalMaterial({
      color: col, metalness: p[0], roughness: p[1], clearcoat: p[2],
      clearcoatRoughness: 0.25, side: THREE.DoubleSide,
    });
  }

  pickAt(x, y) {
    if (!this.parts || !this.S.model) return null;
    const r = this.canvas.getBoundingClientRect();
    this.ray = this.ray || new THREE.Raycaster();
    this.ray.setFromCamera(new THREE.Vector2(((x - r.left) / r.width) * 2 - 1, -((y - r.top) / r.height) * 2 + 1), this.camera);
    const hit = this.ray.intersectObjects(this.parts.map((p) => p.mesh), false)[0];
    if (!hit) return null;
    for (const p of this.parts) if (p.mesh === hit.object) return this.S.model.bodies[p.body].region;
    return null;
  }

  setLit(regions) {
    if (!this.parts || !this.S.model) return;
    const col = new THREE.Color(this.token('--hl') || '#ff8a3d').convertSRGBToLinear();
    const black = new THREE.Color(0, 0, 0);
    for (const p of this.parts) {
      p.lit = regions.indexOf(this.S.model.bodies[p.body].region) >= 0;
      p.mesh.material.emissive.copy(p.lit ? col : black);
    }
    this.S.hlT = 0;
    this.S.hlLast = -1;
  }

  setGlow(glow) {
    if (!this.parts) return;
    for (const p of this.parts) if (p.lit) p.mesh.material.emissiveIntensity = glow;
  }

  setMassView(on) {
    if (!this.parts) return;
    for (const p of this.parts) {
      p.mesh.material.transparent = on;
      p.mesh.material.opacity = on ? 0.22 : 1;
      p.mesh.material.depthWrite = !on;
      p.mesh.castShadow = !on;
    }
    for (const b of this.balls) b.mesh.visible = on;
  }

  applyPose(pose, scales, rr) {
    const n = this.S.model.bodies.length;
    for (let i = 0; i < n; i++) {
      const R = pose.R[i], P = pose.P[i];
      this.bodyM[i].set(R[0], R[1], R[2], P[0], R[3], R[4], R[5], P[1], R[6], R[7], R[8], P[2], 0, 0, 0, 1);
      if (scales) {
        const s = scales[i];
        (this.bodyA[i] || (this.bodyA[i] = new THREE.Matrix4())).set(s[0], s[1], s[2], 0, s[3], s[4], s[5], 0, s[6], s[7], s[8], 0, 0, 0, 0, 1);
      } else this.bodyA[i] = null;
    }
    this.placeParts(pose.P[0], rr);
  }

  applySim(d, rr) {
    const n = this.S.model.bodies.length, P = d.P, R = d.R, A = d.A;
    for (let i = 0; i < n; i++) {
      const k = 9 * i, j = 3 * i;
      this.bodyM[i].set(R[k], R[k + 1], R[k + 2], P[j], R[k + 3], R[k + 4], R[k + 5], P[j + 1], R[k + 6], R[k + 7], R[k + 8], P[j + 2], 0, 0, 0, 1);
      if (A) (this.bodyA[i] || (this.bodyA[i] = new THREE.Matrix4())).set(A[k], A[k + 1], A[k + 2], 0, A[k + 3], A[k + 4], A[k + 5], 0, A[k + 6], A[k + 7], A[k + 8], 0, 0, 0, 0, 1);
      else this.bodyA[i] = null;
    }
    this.placeParts([P[0], P[1], P[2]], rr);
  }

  placeGhost(d) {
    const n = this.S.model.bodies.length, P = d.P, R = d.R;
    for (let i = 0; i < n; i++) {
      const k = 9 * i, j = 3 * i;
      this.ghostM[i].set(R[k], R[k + 1], R[k + 2], P[j], R[k + 3], R[k + 4], R[k + 5], P[j + 1], R[k + 6], R[k + 7], R[k + 8], P[j + 2], 0, 0, 0, 1);
    }
    this.placeGhostParts();
  }

  placeGhostParts() {
    this.ghostParts.forEach((p, k) => {
      const part = this.parts[k];
      const pre = this.S.skinReady ? part.pre : this.bodyA[p.body];
      const m = p.mesh.matrix;
      if (p.mesh.geometry !== part.mesh.geometry) p.mesh.geometry = part.mesh.geometry;
      m.copy(this.ghostM[p.body]);
      if (pre) m.multiply(pre);
      m.multiply(p.local);
      p.mesh.matrixWorldNeedsUpdate = true;
    });
  }

  // A copy of a simulator snapshot as place + quaternion per link, so two
  // steps can be blended on the screen's own clock.
  snapOf(d) {
    this.mixQa = this.mixQa || new THREE.Quaternion();
    this.mixQb = this.mixQb || new THREE.Quaternion();
    this.mixM = this.mixM || new THREE.Matrix4();
    const n = d.P.length / 3, R = d.R;
    const s = { P: new Float64Array(d.P), Q: new Float64Array(4 * n), A: d.A };
    for (let i = 0; i < n; i++) {
      const k = 9 * i;
      this.mixM.set(R[k], R[k + 1], R[k + 2], 0, R[k + 3], R[k + 4], R[k + 5], 0, R[k + 6], R[k + 7], R[k + 8], 0, 0, 0, 0, 1);
      this.mixQa.setFromRotationMatrix(this.mixM);
      s.Q[4 * i] = this.mixQa.x; s.Q[4 * i + 1] = this.mixQa.y; s.Q[4 * i + 2] = this.mixQa.z; s.Q[4 * i + 3] = this.mixQa.w;
    }
    return s;
  }

  mixMats(a, b, t, M) {
    const n = a.P.length / 3, u = 1 - t;
    for (let i = 0; i < n; i++) {
      const k = 4 * i, j = 3 * i;
      this.mixQa.set(a.Q[k], a.Q[k + 1], a.Q[k + 2], a.Q[k + 3]);
      if (t > 0) {
        this.mixQb.set(b.Q[k], b.Q[k + 1], b.Q[k + 2], b.Q[k + 3]);
        this.mixQa.slerp(this.mixQb, t);
      }
      M[i].makeRotationFromQuaternion(this.mixQa);
      M[i].setPosition(u * a.P[j] + t * b.P[j], u * a.P[j + 1] + t * b.P[j + 1], u * a.P[j + 2] + t * b.P[j + 2]);
    }
  }

  applyLiveMix(a, b, t) {
    const n = this.S.model.bodies.length, A = b.sim.A, u = 1 - t;
    this.mixMats(a.sim, b.sim, t, this.bodyM);
    for (let i = 0; i < n; i++) {
      const k = 9 * i;
      if (A) (this.bodyA[i] || (this.bodyA[i] = new THREE.Matrix4())).set(A[k], A[k + 1], A[k + 2], 0, A[k + 3], A[k + 4], A[k + 5], 0, A[k + 6], A[k + 7], A[k + 8], 0, 0, 0, 0, 1);
      else this.bodyA[i] = null;
    }
    this.placeParts([u * a.sim.P[0] + t * b.sim.P[0], u * a.sim.P[1] + t * b.sim.P[1], u * a.sim.P[2] + t * b.sim.P[2]], this.S.rr);
    const g = !!(this.S.monitor && a.ghost && b.ghost);
    this.ghost.visible = g;
    if (g) { this.mixMats(a.ghost, b.ghost, t, this.ghostM); this.placeGhostParts(); }
  }

  placeParts(root, rr) {
    for (const p of this.parts) {
      const pre = this.S.skinReady ? p.pre : this.bodyA[p.body];
      const m = p.mesh.matrix;
      m.copy(this.bodyM[p.body]);
      if (pre) m.multiply(pre);
      m.multiply(p.local);
      p.mesh.matrixWorldNeedsUpdate = true;
    }
    if (this.S.showMass) {
      for (const b of this.balls) {
        const body = this.S.model.bodies[b.body];
        const v = new THREE.Vector3(body.ipos[0], body.ipos[1], body.ipos[2]);
        if (this.bodyA[b.body]) v.applyMatrix4(this.bodyA[b.body]);
        v.applyMatrix4(this.bodyM[b.body]);
        const ratio = rr ? (rr.mass[body.region] || 1) : 1;
        const rad = 0.034 * Math.cbrt(body.mass * ratio);
        b.mesh.position.copy(v);
        b.mesh.scale.set(rad, rad, rad);
      }
    }
    this.S.rootScene = [root[0], root[2], -root[1]];
  }

  scheduleSkin() { if (this.parts) this.S.skinDirty = true; }

  // rest: standing link frames of the real body (P0, R0) and of the changed
  // body (P1, A); ok: nothing to warp (the real robot as recorded).
  skinApply(rest, ok) {
    const S = this.S, bodies = S.model.bodies, n = bodies.length;
    const t0 = performance.now();
    if (!rest) {
      for (const p of this.parts) { p.pre = null; p.mesh.geometry = p.geo0; }
      S.skinReady = !!ok;
      S.skinInfo = null;
      return;
    }
    if (!this.skinSt || this.skinSt.model !== S.model) {
      this.skinSt = {
        model: S.model,
        st: Warp.structure(bodies.map((b) => b.parent), bodies.map((b) => b.joints.length > 0)),
      };
    }
    const st = this.skinSt.st, D = [], sigma = [];
    let moved = 0;
    for (let i = 0; i < n; i++) {
      D.push([rest.P1[i][0] - rest.P0[i][0], rest.P1[i][1] - rest.P0[i][1], rest.P1[i][2] - rest.P0[i][2]]);
      moved = Math.max(moved, Math.abs(D[i][0]), Math.abs(D[i][1]), Math.abs(D[i][2]));
      // Thickness across the bone: how much the link's stretch lengthens two
      // unit vectors across the bone direction, averaged.
      const A = rest.A ? rest.A[i] : null, b = bodies[i];
      let sg = 1;
      if (A && b.main_child >= 0) {
        const c0 = rest.P0[b.main_child], q0 = rest.P0[i], R = rest.R0[i];
        const wx = c0[0] - q0[0], wy = c0[1] - q0[1], wz = c0[2] - q0[2];
        const wn = Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (wn > 0.03) {
          const u = [(R[0] * wx + R[3] * wy + R[6] * wz) / wn, (R[1] * wx + R[4] * wy + R[7] * wz) / wn, (R[2] * wx + R[5] * wy + R[8] * wz) / wn];
          const h = Math.abs(u[0]) < 0.7 ? [1, 0, 0] : [0, 1, 0];
          const d0 = h[0] * u[0] + h[1] * u[1] + h[2] * u[2];
          let e1 = [h[0] - d0 * u[0], h[1] - d0 * u[1], h[2] - d0 * u[2]];
          const n1 = Math.sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
          e1 = [e1[0] / n1, e1[1] / n1, e1[2] / n1];
          const e2 = [u[1] * e1[2] - u[2] * e1[1], u[2] * e1[0] - u[0] * e1[2], u[0] * e1[1] - u[1] * e1[0]];
          const len = (v) => {
            const x = A[0] * v[0] + A[1] * v[1] + A[2] * v[2];
            const y = A[3] * v[0] + A[4] * v[1] + A[5] * v[2];
            const z = A[6] * v[0] + A[7] * v[1] + A[8] * v[2];
            return Math.sqrt(x * x + y * y + z * z);
          };
          sg = Math.min(2.5, Math.max(0.4, 0.5 * (len(e1) + len(e2))));
        }
      }
      sigma.push(sg);
    }
    const org = rest.P0[0];
    const P0 = rest.P0.map((v) => [v[0] - org[0], v[1] - org[1], v[2] - org[2]]);
    let key = 0, kk = 0;
    for (let i = 0; i < n; i++) {
      for (let c9 = 0; c9 < 9; c9++) key += Math.sin(++kk) * rest.R0[i][c9];
      for (let c9 = 0; c9 < 3; c9++) key += Math.sin(++kk) * P0[i][c9];
    }
    key = Math.round(key * 1e5);
    const bones = Warp.makeBones(st, P0, D, sigma);
    const sets = {};
    let warped = 0, verts = 0, built = 0, pairs = 0;
    let zTop = -1e9;
    for (let i = 0; i < n; i++) if (st.owner[i] === i && st.limb[i] === i) zTop = Math.max(zTop, P0[i][2]);
    for (const p of this.parts) {
      const b = p.body, o = st.owner[b], A = rest.A ? rest.A[b] : null, e = p.local.elements;
      p.pre = null;
      if (st.leaf[o]) {
        const reg = bodies[b].region, head = reg === 'torso' || reg === 'pelvis';
        if (A && !head) p.pre = new THREE.Matrix4().set(A[0], A[1], A[2], 0, A[3], A[4], A[5], 0, A[6], A[7], A[8], 0, 0, 0, 0, 1);
        p.mesh.geometry = p.geo0;
        continue;
      }
      const J = sets[b] || (sets[b] = Warp.boneSet(b, bones, st));
      const R = rest.R0[b], P = P0[b];
      const W = [], w0 = [];
      for (let k = 0; k < 3; k++) {
        for (let j = 0; j < 3; j++) W.push(R[3 * k] * e[4 * j] + R[3 * k + 1] * e[4 * j + 1] + R[3 * k + 2] * e[4 * j + 2]);
        w0.push(P[k] + R[3 * k] * e[12] + R[3 * k + 1] * e[13] + R[3 * k + 2] * e[14]);
      }
      const bb = p.geo0.boundingBox;
      let above = false;
      if (st.trunk[o]) {
        const zc = w0[2] + W[6] * (bb.min.x + bb.max.x) / 2 + W[7] * (bb.min.y + bb.max.y) / 2 + W[8] * (bb.min.z + bb.max.z) / 2;
        let zmin = 1e9;
        for (let ci = 0; ci < 8; ci++) {
          zmin = Math.min(zmin, w0[2] + W[6] * (ci & 1 ? bb.max.x : bb.min.x) + W[7] * (ci & 2 ? bb.max.y : bb.min.y) + W[8] * (ci & 4 ? bb.max.z : bb.min.z));
        }
        above = zc > zTop + 0.04 && zmin > zTop - 0.03;
      }
      if (p.diag < Warp.SMALL || above) {
        const cx = (bb.min.x + bb.max.x) / 2, cy = (bb.min.y + bb.max.y) / 2, cz = (bb.min.z + bb.max.z) / 2;
        const x = [w0[0] + W[0] * cx + W[1] * cy + W[2] * cz, w0[1] + W[3] * cx + W[4] * cy + W[5] * cz, w0[2] + W[6] * cx + W[7] * cy + W[8] * cz];
        const y = Warp.warp(x, J, bones);
        const t = [y[0] - x[0] - D[b][0], y[1] - x[1] - D[b][1], y[2] - x[2] - D[b][2]];
        p.pre = new THREE.Matrix4().makeTranslation(R[0] * t[0] + R[3] * t[1] + R[6] * t[2], R[1] * t[0] + R[4] * t[1] + R[7] * t[2], R[2] * t[0] + R[5] * t[1] + R[8] * t[2]);
        p.mesh.geometry = p.geo0;
        continue;
      }
      if (!p.sk) p.sk = {};
      let c = p.sk[key];
      if (!c) { c = p.sk[key] = this.skinCache(p, W, w0, J, bones); built++; }
      if (!p.own) { p.own = p.geo0.clone(); p.own.boundingBox = null; }
      const dst = p.own.attributes.position.array;
      const n0 = [w0[0] + D[b][0], w0[1] + D[b][1], w0[2] + D[b][2]];
      this.skinFast(c, J, bones, W, n0, dst);
      pairs += c.off[c.m];
      p.own.attributes.position.needsUpdate = true;
      p.own.boundingSphere = null;
      p.own.boundingBox = null;
      p.mesh.geometry = p.own;
      warped++;
      verts += c.m;
    }
    S.skinReady = true;
    S.skinInfo = { ms: performance.now() - t0, parts: warped, vertices: verts, clamped: bones.clamped, moved, built, bonesPerVertex: verts ? pairs / verts : 0 };
  }

  // Per part: each vertex in the real standing pose, and per kept bone its
  // weight, place along the bone and weighted offset from the axis.
  skinCache(p, W, w0, J, bones) {
    const src = p.geo0.attributes.position.array, m = src.length / 3, nb = J.length;
    let cap = m * 4 + 16;
    const c = {
      m, x: new Float32Array(3 * m), off: new Int32Array(m + 1),
      idx: new Uint8Array(cap), w: new Float32Array(cap), ac: new Float32Array(cap), e: new Float32Array(3 * cap),
    };
    const tw = new Float64Array(nb), tac = new Float64Array(nb), te = new Float64Array(3 * nb);
    const EPS2 = 1e-4;
    let t = 0;
    const grow = (A0, n1) => { const B0 = new A0.constructor(n1); B0.set(A0); return B0; };
    for (let q = 0; q < m; q++) {
      const vx = src[3 * q], vy = src[3 * q + 1], vz = src[3 * q + 2];
      const px = w0[0] + W[0] * vx + W[1] * vy + W[2] * vz;
      const py = w0[1] + W[3] * vx + W[4] * vy + W[5] * vz;
      const pz = w0[2] + W[6] * vx + W[7] * vy + W[8] * vz;
      c.x[3 * q] = px; c.x[3 * q + 1] = py; c.x[3 * q + 2] = pz;
      let sw = 0;
      for (let k = 0; k < nb; k++) {
        const j = J[k], a = bones.A[j], u = bones.u[j], l = bones.L[j];
        const rx = px - a[0], ry = py - a[1], rz = pz - a[2];
        const al = rx * u[0] + ry * u[1] + rz * u[2];
        const ac = al < 0 ? 0 : al > l ? l : al;
        const ex = rx - ac * u[0], ey = ry - ac * u[1], ez = rz - ac * u[2];
        const d2 = ex * ex + ey * ey + ez * ez + EPS2, w = 1 / (d2 * d2);
        tw[k] = w; tac[k] = ac;
        te[3 * k] = rx - al * u[0]; te[3 * k + 1] = ry - al * u[1]; te[3 * k + 2] = rz - al * u[2];
        sw += w;
      }
      const cut = sw * 2e-4;
      let kept = 0;
      for (let k = 0; k < nb; k++) if (tw[k] >= cut) kept += tw[k];
      if (t + nb > cap) {
        cap = Math.max(cap * 2, t + nb);
        c.idx = grow(c.idx, cap); c.w = grow(c.w, cap); c.ac = grow(c.ac, cap); c.e = grow(c.e, 3 * cap);
      }
      c.off[q] = t;
      for (let k = 0; k < nb; k++) if (tw[k] >= cut) {
        const wn = tw[k] / kept;
        c.idx[t] = k; c.w[t] = wn; c.ac[t] = tac[k];
        c.e[3 * t] = wn * te[3 * k]; c.e[3 * t + 1] = wn * te[3 * k + 1]; c.e[3 * t + 2] = wn * te[3 * k + 2];
        t++;
      }
    }
    c.off[m] = t;
    return c;
  }

  skinFast(c, J, bones, W, n0, dst) {
    const nb = J.length;
    const Dp = new Float64Array(3 * nb), Dd = new Float64Array(3 * nb);
    const Rr = new Float64Array(nb), Li = new Float64Array(nb), G = new Float64Array(nb);
    for (let k = 0; k < nb; k++) {
      const j = J[k];
      Dp[3 * k] = bones.Dp[j][0]; Dp[3 * k + 1] = bones.Dp[j][1]; Dp[3 * k + 2] = bones.Dp[j][2];
      Dd[3 * k] = bones.Dd[j][0]; Dd[3 * k + 1] = bones.Dd[j][1]; Dd[3 * k + 2] = bones.Dd[j][2];
      Rr[k] = bones.r[j];
      Li[k] = bones.L[j] > 1e-6 ? 1 / Math.max(bones.L[j] - 2 * bones.r[j], 1e-9) : 0;
      G[k] = bones.sg[j] - 1;
    }
    const x = c.x, off = c.off, idx = c.idx, w = c.w, acA = c.ac, e = c.e, m = c.m;
    for (let q = 0; q < m; q++) {
      let ox = 0, oy = 0, oz = 0;
      for (let t = off[q]; t < off[q + 1]; t++) {
        const k = idx[t];
        const sv = Li[k] ? Warp.ramp((acA[t] - Rr[k]) * Li[k]) : 1;
        const g = G[k], wk = w[t];
        ox += wk * (Dp[3 * k] + sv * Dd[3 * k]) + g * e[3 * t];
        oy += wk * (Dp[3 * k + 1] + sv * Dd[3 * k + 1]) + g * e[3 * t + 1];
        oz += wk * (Dp[3 * k + 2] + sv * Dd[3 * k + 2]) + g * e[3 * t + 2];
      }
      const ax = x[3 * q] + ox - n0[0], ay = x[3 * q + 1] + oy - n0[1], az = x[3 * q + 2] + oz - n0[2];
      dst[3 * q] = W[0] * ax + W[3] * ay + W[6] * az;
      dst[3 * q + 1] = W[1] * ax + W[4] * ay + W[7] * az;
      dst[3 * q + 2] = W[2] * ax + W[5] * ay + W[8] * az;
    }
  }

  // The monitor plot: mean joint error (deg) and pelvis height error (cm)
  // over the whole motion, one sample per drawn frame.
  monitorTrace(eng, fmt) {
    const L = this.S.live, c = eng.clips[eng.ci], n = c.frames;
    if (!L.trace || L.trace.eng !== eng || L.trace.ci !== eng.ci || L.trace.n !== n || eng.f < L.trace.f) {
      L.trace = { eng, ci: eng.ci, n, f: 0, je: new Float32Array(n), h: new Float32Array(n), sum: 0, cnt: 0, max: 0, hmax: 0, tmax: 0 };
    }
    const tr = L.trace, f = Math.min(n - 1, eng.f);
    const je = eng.jointError() * DEG, h = Math.abs(eng.err[0]) * 100;
    if (f > tr.f || !tr.cnt) {
      tr.sum += je; tr.cnt++;
      tr.max = Math.max(tr.max, je); tr.hmax = Math.max(tr.hmax, h);
      tr.tmax = Math.max(tr.tmax, Math.abs(eng.err[1]));
    }
    for (let k = tr.f; k <= f; k++) { tr.je[k] = je; tr.h[k] = h; }
    tr.f = f;
    const cv = document.getElementById('trace');
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const W = cv.clientWidth, H = cv.clientHeight;
    if (!W) return;
    if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    const g = cv.getContext('2d');
    const top = 20, hh = H - top - 6;
    const x = (i) => 8 + (W - 16) * i / Math.max(1, n - 1);
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    const JMAX = 20, HMAX = 30;
    const yj = (v) => top + hh * (1 - Math.min(v, JMAX) / JMAX);
    const yh = (v) => top + hh * (1 - Math.min(v, HMAX) / HMAX);
    g.lineWidth = 1;
    g.strokeStyle = this.token('--line');
    g.beginPath(); g.moveTo(8, top + hh); g.lineTo(W - 8, top + hh); g.stroke();
    g.setLineDash([4, 4]);
    g.strokeStyle = this.token('--bad');
    g.beginPath(); g.moveTo(8, yh(25)); g.lineTo(W - 8, yh(25)); g.stroke();
    g.setLineDash([]);
    const line = (a, y, col) => {
      g.strokeStyle = col; g.lineWidth = 1.6;
      g.beginPath();
      for (let i = 0; i <= tr.f; i++) { if (i) g.lineTo(x(i), y(a[i])); else g.moveTo(x(i), y(a[i])); }
      g.stroke();
    };
    line(tr.h, yh, this.token('--muted'));
    line(tr.je, yj, this.token('--accent'));
    if (eng.failed >= 0) {
      g.strokeStyle = this.token('--bad'); g.lineWidth = 2;
      g.beginPath(); g.moveTo(x(eng.failed), top); g.lineTo(x(eng.failed), top + hh); g.stroke();
    }
    g.font = '11px ' + (this.token('--mono') || 'ui-monospace, monospace');
    g.textBaseline = 'top';
    g.fillStyle = this.token('--accent');
    g.textAlign = 'left';
    g.fillText('joints ' + fmt(je, 1) + ' deg off (mean ' + fmt(tr.sum / Math.max(1, tr.cnt), 1) + ', max ' + fmt(tr.max, 1) + ')', 8, 3);
    g.fillStyle = this.token('--muted');
    g.textAlign = 'right';
    g.fillText('pelvis height ' + fmt(h, 1) + ' cm off (max ' + fmt(tr.hmax, 1) + ', limit 25)  tilt max ' + fmt(tr.tmax, 2) + ' (limit 0.8)  place ' + fmt(eng.away || 0, 2) + ' m off', W - 8, 3);
    g.textAlign = 'left';
  }

  // Camera, sun and rim follow the target; then draw.
  present(cam) {
    const ce = Math.cos(cam.el);
    this.camera.position.set(
      cam.target.x + cam.dist * ce * Math.sin(cam.az),
      cam.target.y + cam.dist * Math.sin(cam.el),
      cam.target.z + cam.dist * ce * Math.cos(cam.az));
    this.camera.lookAt(cam.target.x, cam.target.y, cam.target.z);
    this.sun.position.set(cam.target.x + 8 * this.sunDir[0], 8 * this.sunDir[1], cam.target.z + 8 * this.sunDir[2]);
    this.sun.target.position.set(cam.target.x, 0, cam.target.z);
    this.rim.position.set(cam.target.x + 8 * this.rimDir[0], 8 * this.rimDir[1], cam.target.z + 8 * this.rimDir[2]);
    this.rim.target.position.set(cam.target.x, 0, cam.target.z);
    if (this.ring) this.ring.position.set(cam.target.x, -cam.target.z, 0.004);
    this.renderer.render(this.scene, this.camera);
  }
}
