// Reference-motion retargeting, computed in the page on the simulator's own
// kinematics. Two cases share one solver:
//   same robot, new proportions: the recorded reference is refitted so feet
//     land where the scaled source puts them, hands stay off the floor, and
//     arms keep clear of the body;
//   robot to robot ("carry"): another robot's reference is mapped through the
//     shared joint slots onto this robot's real body first.
// The solver is damped least squares over root pose + native joint angles,
// warm-started from the previous frame. Root rows of the Jacobian are closed
// form; joint columns come from finite differences of mj_kinematics.

import { quatMul, matToQuat } from './kinematics.js';

const W = {
  foot: 1.0, footRot: 0.2, pelvisXY: 0.3, pelvisRot: 1.0, hand: 1.0,
  self: 10.0, selfHold: 1.0, selfSlow: 1.0,
  leg: 0.06, rest: 0.3, floor: 3.0,
};
const SELF = { safe: 0.03, band: 0.04, far: 0.08, wrong: 0.02, rows: 10, step: 0.05, catch: 0.03 };
const MU = 1e-5, FD_EPS = 1e-4;
const HAND = { min: 0.03, on: 0.10, off: 0.22 };

// Small rotation vector -> quaternion (half-angle shortcut below 1e-12 rad).
function rotVecToQuat(v) {
  const a = Math.hypot(v[0], v[1], v[2]);
  if (a < 1e-12) return [1, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]];
  const s = Math.sin(a / 2) / a;
  return [Math.cos(a / 2), s * v[0], s * v[1], s * v[2]];
}

// World-frame rotation vector taking attitude A to attitude B (both row-major
// 3x3 at the given offsets), small-angle form: half the sum of column crosses.
function attitudeError(A, oa, B, ob, out, oo) {
  let x = 0, y = 0, z = 0;
  for (let c = 0; c < 3; c++) {
    const ax = A[oa + c], ay = A[oa + 3 + c], az = A[oa + 6 + c];
    const bx = B[ob + c], by = B[ob + 3 + c], bz = B[ob + 6 + c];
    x += ay * bz - az * by; y += az * bx - ax * bz; z += ax * by - ay * bx;
  }
  out[oo] = 0.5 * x; out[oo + 1] = 0.5 * y; out[oo + 2] = 0.5 * z;
}

// Cholesky solve of a symmetric positive definite system; A is overwritten
// with its factor, b becomes the solution.
function solveSPD(A, b, n) {
  for (let j = 0; j < n; j++) {
    let s = A[j * n + j];
    for (let k = 0; k < j; k++) s -= A[j * n + k] * A[j * n + k];
    const d = Math.sqrt(Math.max(s, 1e-18));
    A[j * n + j] = d;
    for (let i = j + 1; i < n; i++) {
      let t = A[i * n + j];
      for (let k = 0; k < j; k++) t -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = t / d;
    }
  }
  for (let i = 0; i < n; i++) {
    let t = b[i];
    for (let k = 0; k < i; k++) t -= A[i * n + k] * b[k];
    b[i] = t / A[i * n + i];
  }
  for (let i = n - 1; i >= 0; i--) {
    let t = b[i];
    for (let k = i + 1; k < n; k++) t -= A[k * n + i] * b[k];
    b[i] = t / A[i * n + i];
  }
}

const clock = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

// engine: the live engine (mj, body, G, n, nat, model0, model, q, selfAvoid,
//   ikIterations, selfMeasure). clip: carries the source reference in
//   p0/R0/q0 (canonical slots) plus the simple refit's root height in p.
// source: present for robot-to-robot carry {model, body, G, n, p, R, q}.
// Writes clip.p/R/v/w/q/qd/qpos0/qvel0; returns measurements.
export function retargetMotion(engine, clip, source) {
  const tStart = clock();
  const cross = !!source, mj = engine.mj;
  const B = engine.body, G = engine.G, tr = B.tr, n = engine.n;
  const J = tr.mask.length, nF = clip.refFrames;
  const m0 = cross ? source.model : engine.model0;
  const B0 = cross ? source.body : B, G0 = cross ? source.G : G;
  const n0 = cross ? source.n : n, tr0 = B0.tr;
  const m1 = cross ? engine.model0 : engine.model;
  const q = cross ? null : engine.q;
  const sP = cross ? source.p : clip.p0, sR = cross ? source.R : clip.R0, sQ = cross ? source.q : clip.q0;

  if (!engine.ikd0) engine.ikd0 = new mj.MjData(engine.model0);
  if (cross) { if (!source.data) source.data = new mj.MjData(m0); }
  else if (!engine.ikd1 || engine.ikd1Model !== m1) {
    if (engine.ikd1) engine.ikd1.delete();
    engine.ikd1 = new mj.MjData(m1); engine.ikd1Model = m1;
  }
  const d0 = cross ? source.data : engine.ikd0, d1 = cross ? engine.ikd0 : engine.ikd1;
  const nv = 6 + n;

  // root: the free body whose pose the reference stores. pelvis: the body
  // whose place/attitude the rows ask for (root here; the leg-carrying body
  // when carrying between robots).
  const feet = [G.tracked[3], G.tracked[6]], hands = [G.tracked[10], G.tracked[13]];
  const root = G.root, pelvis = cross ? G.pelvis : G.root;
  const feet0 = [G0.tracked[3], G0.tracked[6]], hands0 = [G0.tracked[10], G0.tracked[13]];
  const pelvis0 = cross ? G0.pelvis : G0.root;
  const r = G.ref.left_, r0 = G0.ref.left_, ql = q ? q.len : { thigh: 1, shank: 1 };
  const lam = (r.len.thigh * ql.thigh + r.len.shank * ql.shank) / (r0.len.thigh + r0.len.shank);
  let a0 = r0.foot.height, a1 = r.foot.height * (q ? q.foot.z : 1);

  const slotOf = new Int32Array(n).fill(-1), slotOf0 = new Int32Array(n0).fill(-1);
  for (let s = 0; s < J; s++) {
    if (tr.mask[s]) slotOf[tr.index[s]] = s;
    if (tr0.mask[s]) slotOf0[tr0.index[s]] = s;
  }
  const srcNative = (f, i) => {
    const s = slotOf0[i];
    return s < 0 ? B0.q0n[i] : sQ[J * f + s] * tr0.sign[s] + tr0.offset[s];
  };
  const nativeOf = (src, f, i) => {
    const s = slotOf[i];
    return s < 0 || !tr0.mask[s] ? B.q0n[i] : src[J * f + s] * tr.sign[s] + tr.offset[s];
  };
  const placeBody = (d, Bx, nx, p, qt, joints) => {
    const qp = d.qpos;
    qp[0] = p[0]; qp[1] = p[1]; qp[2] = p[2];
    qp[3] = qt[0]; qp[4] = qt[1]; qp[5] = qt[2]; qp[6] = qt[3];
    for (let i = 0; i < nx; i++) qp[Bx.qadr[i]] = joints[i];
  };
  const place = (d, p, qt, joints) => placeBody(d, B, n, p, qt, joints);
  const jn = new Float64Array(n), jn0 = new Float64Array(n0);
  for (let i = 0; i < n; i++) jn[i] = B.q0n[i];
  for (let i = 0; i < n0; i++) jn0[i] = B0.q0n[i];

  // Ankle heights measured in the simulator: stand each body flat, drop the
  // root until the lowest foot origin sits on the floor plane, take the
  // deepest floor contact under a foot link (or anything below it).
  const flatHeight = (m, d, Bx, nx, jx, ft) => {
    placeBody(d, Bx, nx, [0, 0, 1], [1, 0, 0, 0], jx);
    mj.mj_kinematics(m, d);
    d.qpos[2] = 1 - Math.min(d.xpos[3 * ft[0] + 2], d.xpos[3 * ft[1] + 2]);
    mj.mj_forward(m, d);
    let h = 0;
    const underFoot = (g) => {
      for (let b = m.geom_bodyid[g], k = 0; b > 0 && k < 64; b = m.body_parentid[b], k++)
        if (b === ft[0] || b === ft[1]) return true;
      return false;
    };
    for (let i = 0; i < d.ncon; i++) {
      const k = d.contact.get(i);
      const p1 = m.geom_type[k.geom1] === 0, p2 = m.geom_type[k.geom2] === 0;
      if ((p1 && underFoot(k.geom2)) || (p2 && underFoot(k.geom1))) h = Math.max(h, -k.dist);
    }
    return h;
  };
  let flatHeights = null;
  try {
    const h0 = flatHeight(m0, d0, B0, n0, jn0, feet0), h1 = flatHeight(m1, d1, B, n, jn, feet);
    if (h0 > 0.005 && h1 > 0.005) { a0 = h0; a1 = h1; flatHeights = [h0, h1]; }
  } catch (e) { /* keep the geometry table's values */ }
  placeBody(d0, B0, n0, [0, 0, 1], [1, 0, 0, 0], jn0); mj.mj_kinematics(m0, d0);
  place(d1, [0, 0, 1], [1, 0, 0, 0], jn); mj.mj_kinematics(m1, d1);

  // ---- arm-vs-body clearance rows (same robot, changed proportions only) ----
  // Soft least-squares rows keep each arm shape at SELF.safe from shapes on
  // other limbs (or at the source's own distance where it comes closer). The
  // push direction's side is remembered per pair so a hand that started on
  // one side of a thigh is not pushed through it. Only the arm's own joints
  // answer these rows. Pairs that touch while the real robot stands are left
  // out (neighbouring links).
  let sc = null, distBuf = null;
  if (!cross && engine.selfAvoid !== false && typeof mj.mj_geomDistance === 'function' &&
      mj.DoubleBuffer && m0.ngeom === m1.ngeom && m0.nbody === m1.nbody) {
    try {
      distBuf = new mj.DoubleBuffer(6);
      const chainUp = (b) => {
        const s = [];
        for (let x = b, k = 0; x > 0 && k < 64; x = m1.body_parentid[x], k++) s.push(x);
        return s;
      };
      const rightSet = new Set(chainUp(hands[1]));
      const common = chainUp(hands[0]).find((x) => rightSet.has(x)) || 0;
      const armTop = hands.map((h) => {
        let x = h;
        for (let k = 0; k < 64 && x > 0 && m1.body_parentid[x] !== common; k++) x = m1.body_parentid[x];
        return x;
      });
      const armOf = new Int8Array(m1.nbody).fill(-1);
      for (let b = 1; b < m1.nbody; b++)
        for (const x of chainUp(b)) {
          if (x === armTop[0]) { armOf[b] = 0; break; }
          if (x === armTop[1]) { armOf[b] = 1; break; }
        }
      const solid = (g) => m1.geom_type[g] !== 0 && m1.geom_bodyid[g] > 0 &&
        (m1.geom_contype[g] !== 0 || m1.geom_conaffinity[g] !== 0);
      const pairs = []; let leftOut = 0, sameLinks = true;
      for (let g = 0; g < m1.ngeom; g++) if (m0.geom_bodyid[g] !== m1.geom_bodyid[g]) sameLinks = false;
      if (sameLinks && common > 0 && armTop[0] > 0 && armTop[1] > 0)
        for (let g1 = 0; g1 < m1.ngeom; g1++) {
          const b1 = m1.geom_bodyid[g1], k1 = armOf[b1];
          if (k1 < 0 || !solid(g1)) continue;
          for (let g2 = 0; g2 < m1.ngeom; g2++) {
            const b2 = m1.geom_bodyid[g2], k2 = armOf[b2];
            if (!solid(g2) || k2 === k1 || (k2 >= 0 && g2 < g1) ||
                m1.body_parentid[b1] === b2 || m1.body_parentid[b2] === b1) continue;
            if (mj.mj_geomDistance(m0, d0, g1, g2, 0.05, distBuf) < 0.005) { leftOut++; continue; }
            pairs.push(g1, g2);
          }
        }
      const armJ = new Uint8Array(n);
      for (let i = 0; i < n; i++) armJ[i] = armOf[m1.jnt_bodyid[engine.nat[i]]] + 1;
      if (pairs.length) sc = {
        pairs: Int32Array.from(pairs), n: pairs.length / 2, left: leftOut, armJ,
        held: new Uint8Array(pairs.length / 2), act: [], near: [], armOf,
        f: 0, src: false, dir: new Float64Array(3 * pairs.length / 2),
        frames: 0, before: 0, after: 0, framesBefore: 0, framesAfter: 0, rate: 0,
      };
    } catch (e) { sc = null; }
  }

  // Signed distance + nearest points, or null beyond `far`.
  const pairDist = (m, d, g1, g2, far) => {
    const r = mj.mj_geomDistance(m, d, g1, g2, far, distBuf);
    if (!(r < far - 1e-9)) return null;
    const v = distBuf.GetView();
    return [r, v[0], v[1], v[2], v[3], v[4], v[5]];
  };
  const worldToLocal = (d, b, x, y, z) => {
    const R = d.xmat, o = 9 * b, P = d.xpos;
    x -= P[3 * b]; y -= P[3 * b + 1]; z -= P[3 * b + 2];
    return [R[o] * x + R[o + 3] * y + R[o + 6] * z, R[o + 1] * x + R[o + 4] * y + R[o + 7] * z, R[o + 2] * x + R[o + 5] * y + R[o + 8] * z];
  };
  const localToWorld = (d, b, v) => {
    const R = d.xmat, o = 9 * b;
    return [R[o] * v[0] + R[o + 1] * v[1] + R[o + 2] * v[2], R[o + 3] * v[0] + R[o + 4] * v[1] + R[o + 5] * v[2], R[o + 6] * v[0] + R[o + 7] * v[1] + R[o + 8] * v[2]];
  };
  const worldToLocalVec = (d, b, v) => {
    const R = d.xmat, o = 9 * b;
    return [R[o] * v[0] + R[o + 3] * v[1] + R[o + 6] * v[2], R[o + 1] * v[0] + R[o + 4] * v[1] + R[o + 7] * v[2], R[o + 2] * v[0] + R[o + 5] * v[1] + R[o + 8] * v[2]];
  };
  // Distance with its side: [signed distance, push direction (3), flipped?].
  // A pair found on the far side of the remembered direction is reported as
  // inside, so the row pushes it back along the kept side.
  const withSide = (k, kept, mayFlip) => {
    const dd = k[0], ok = Math.abs(dd) > 1e-6;
    const nx = ok ? (k[4] - k[1]) / dd : (kept ? kept[0] : 0);
    const ny = ok ? (k[5] - k[2]) / dd : (kept ? kept[1] : 0);
    const nz = ok ? (k[6] - k[3]) / dd : (kept ? kept[2] : 1);
    if (!kept || nx * kept[0] + ny * kept[1] + nz * kept[2] >= 0 || !(dd < 0 || mayFlip))
      return [dd, nx, ny, nz, 0];
    return [-Math.abs(dd) - SELF.wrong, kept[0], kept[1], kept[2], 1];
  };
  // Distance asked of pair i this frame: SELF.safe, or the source robot's own
  // distance where it comes closer (touching hands stay touching).
  const askedDist = (i) => {
    const S = sc, f = S.f;
    if (!S.src) {
      for (let j = 0; j < n0; j++) jn0[j] = srcNative(f, j);
      placeBody(d0, B0, n0, [sP[3 * f], sP[3 * f + 1], sP[3 * f + 2]], matToQuat(sR.subarray(9 * f, 9 * f + 9)), jn0);
      mj.mj_kinematics(m0, d0);
      S.src = true;
    }
    return Math.min(SELF.safe, mj.mj_geomDistance(m0, d0, S.pairs[2 * i], S.pairs[2 * i + 1], SELF.safe, distBuf));
  };
  // Which pairs get a row this frame, decided on the source's angles placed
  // on the new body (the pose now in d1).
  const selectSelfRows = (f) => {
    const S = sc, gx = d1.geom_xpos, rb = m1.geom_rbound, cand = [];
    S.act = []; S.near = [];
    for (let i = 0; i < S.n; i++) {
      const g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1];
      const gap = Math.hypot(gx[3 * g1] - gx[3 * g2], gx[3 * g1 + 1] - gx[3 * g2 + 1], gx[3 * g1 + 2] - gx[3 * g2 + 2]) - rb[g1] - rb[g2];
      if (gap < SELF.far) cand.push(i);
      else if (S.held[i] === 3) cand.push(-1 - i);
      else S.held[i] = 0;
    }
    S.f = f; S.src = false;
    if (!cand.length) return;
    let deepest = 0;
    for (const c of cand) {
      const i = c < 0 ? -1 - c : c;
      const g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1], b2 = m1.geom_bodyid[g2];
      const kp = c < 0 ? null : pairDist(m1, d1, g1, g2, SELF.far);
      if (!kp && S.held[i] !== 3) { S.held[i] = 0; continue; }
      const sideful = S.armOf[b2] < 0;   // arm-vs-arm pairs keep no side
      const nb = sideful && S.held[i] ? [S.dir[3 * i], S.dir[3 * i + 1], S.dir[3 * i + 2]] : null;
      const thr = askedDist(i);
      const sp = kp ? withSide(kp, nb ? localToWorld(d1, b2, nb) : null, S.held[i] === 2) : [1, 0, 0, 1, 0];
      if (!kp) {
        S.act.push({ i, g1, g2, b1: m1.geom_bodyid[g1], b2, nb, sideful, on: false, thr, w: W.self, tgt: thr, need: thr - 1, other: false, now: null, l1: null, l2: null, nd: null, goal: 0 });
        continue;
      }
      if (kp[0] - thr < deepest) deepest = kp[0] - thr;
      S.near.push(g1, g2, thr);
      if (sp[0] >= thr + SELF.band && S.held[i] !== 3) { S.held[i] = 0; continue; }
      const a = { i, g1, g2, b1: m1.geom_bodyid[g1], b2, nb, sideful, on: false, thr, w: W.self, tgt: thr, need: thr - sp[0], other: sp[4] === 1, now: null, l1: null, l2: null, nd: null, goal: 0 };
      if (sp[0] < thr) {
        if (sp[4] && kp[0] > 0) { const y = Math.min(1, kp[0] / SELF.far); a.w *= 1 - y * y * (3 - 2 * y); }
        S.held[i] = sp[4] ? 2 : 1;
        S.act.push(a);
      } else if (S.held[i] === 3) S.act.push(a);
      else S.held[i] = 0;
    }
    if (deepest < -0.005) S.framesBefore++;
    if (deepest < S.before) S.before = deepest;
    if (S.act.length > 1) {
      // one row per link pair: whichever shape pair lacks the most
      const best = new Map();
      for (const a of S.act) {
        const key = a.b1 * 4096 + a.b2, o = best.get(key);
        if (!o || a.need > o.need) best.set(key, a);
      }
      if (best.size < S.act.length) {
        const keep = new Set(best.values());
        for (const a of S.act) if (!keep.has(a)) S.held[a.i] = 0;
        S.act = S.act.filter((a) => keep.has(a));
      }
    }
    if (S.act.length > SELF.rows) {
      S.act.sort((a, b) => b.w * Math.max(0, b.need) - a.w * Math.max(0, a.need));
      for (let j = SELF.rows; j < S.act.length; j++) S.held[S.act[j].i] = 0;
      S.act.length = SELF.rows;
    }
    if (S.act.length) S.frames++;
  };
  // Rows for the current iterate: nearest points ride on their links; the row
  // measures their separation along the push direction.
  const updateSelfRows = () => {
    // Pairs the iterate itself brought too close get a row from now on.
    if (sc.act.length < SELF.rows && sc.act.some((a) => a.on || a.nd === null)) {
      const S = sc, gx = d1.geom_xpos, rb = m1.geom_rbound;
      for (let i = 0; i < S.n && S.act.length < SELF.rows; i++) {
        if (S.held[i]) continue;
        const g1 = S.pairs[2 * i], g2 = S.pairs[2 * i + 1];
        if (Math.hypot(gx[3 * g1] - gx[3 * g2], gx[3 * g1 + 1] - gx[3 * g2 + 1], gx[3 * g1 + 2] - gx[3 * g2 + 2]) - rb[g1] - rb[g2] >= 0) continue;
        const k = pairDist(m1, d1, g1, g2, SELF.safe);
        if (!k) continue;
        const b1 = m1.geom_bodyid[g1], b2 = m1.geom_bodyid[g2];
        if (S.act.some((x) => x.b1 === b1 && x.b2 === b2)) continue;
        const thr = askedDist(i);
        if (k[0] < thr - 0.002) {
          S.held[i] = 3;
          S.act.push({ i, g1, g2, b1, b2, nb: null, sideful: S.armOf[b2] < 0, on: false, thr, w: W.self, tgt: thr, need: 0, other: false, now: null, l1: null, l2: null, nd: null, goal: 0 });
        }
      }
    }
    for (const a of sc.act) {
      const k = pairDist(m1, d1, a.g1, a.g2, 3.0);
      if (!k) { a.nd = null; a.on = false; continue; }
      const s = withSide(k, a.nb ? localToWorld(d1, a.b2, a.nb) : null, a.other);
      if (a.sideful) a.now = s[4] ? a.nb : worldToLocalVec(d1, a.b2, [s[1], s[2], s[3]]);
      // Full weight pushing out; inside SELF.catch beyond the target it pulls
      // in weakly so a released row does not let the arm snap back; farther
      // out the row is off.
      a.on = s[0] < a.tgt + SELF.catch;
      a.pull = s[0] > a.tgt;
      a.sNow = s[0];
      a.l1 = worldToLocal(d1, a.b1, k[1], k[2], k[3]);
      a.l2 = worldToLocal(d1, a.b2, k[4], k[5], k[6]);
      a.nd = [s[1], s[2], s[3]];
      a.goal = a.nd[0] * (k[4] - k[1]) + a.nd[1] * (k[5] - k[2]) + a.nd[2] * (k[6] - k[3]) +
        Math.max(-SELF.step, Math.min(SELF.step, a.tgt - s[0]));
    }
  };
  const selfSeparation = (a) => {
    const P = d1.xpos, p1 = localToWorld(d1, a.b1, a.l1), p2 = localToWorld(d1, a.b2, a.l2);
    return a.nd[0] * (P[3 * a.b2] + p2[0] - P[3 * a.b1] - p1[0]) +
      a.nd[1] * (P[3 * a.b2 + 1] + p2[1] - P[3 * a.b1 + 1] - p1[1]) +
      a.nd[2] * (P[3 * a.b2 + 2] + p2[2] - P[3 * a.b1 + 2] - p1[2]);
  };

  // Feet axis in the standing root frame, and each foot's sideways shift onto
  // the new hips.
  const rel = (d, b, a, j) => d.xpos[3 * b + j] - d.xpos[3 * a + j];
  let ux = rel(d0, feet0[0], pelvis0, 0) - rel(d0, feet0[1], pelvis0, 0);
  let uy = rel(d0, feet0[0], pelvis0, 1) - rel(d0, feet0[1], pelvis0, 1);
  { const un = Math.hypot(ux, uy) || 1; ux /= un; uy /= un; }
  const side = [0, 1].map((k) =>
    (rel(d1, feet[k], pelvis, 0) - lam * rel(d0, feet0[k], pelvis0, 0)) * ux +
    (rel(d1, feet[k], pelvis, 1) - lam * rel(d0, feet0[k], pelvis0, 1)) * uy);
  // Carry: relative turn of the two robots' standing foot frames, and the
  // standing heights of source pelvis / this root.
  const footTurn = [null, null];
  if (cross) for (let k = 0; k < 2; k++) {
    footTurn[k] = new Float64Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
      let t = 0;
      for (let e = 0; e < 3; e++) t += d0.xmat[9 * feet0[k] + 3 * e + i] * d1.xmat[9 * feet[k] + 3 * e + j];
      footTurn[k][3 * i + j] = t;
    }
  }
  const hPel0 = rel(d0, pelvis0, feet0[0], 2) + a0, hRoot1 = rel(d1, root, feet[0], 2) + a1;

  // Far end of each hand in the hand link's frame: the collision shape (on
  // the hand link or below) reaching farthest, centre plus bounding radius.
  const handTip = [null, null];
  try {
    for (let k = 0; k < 2; k++) {
      const h = hands[k]; let best = 0.02, bx = 0, by = 0, bz = 0;
      for (let g = 0; g < m1.ngeom; g++) {
        let b = m1.geom_bodyid[g], inHand = false;
        for (let c = 0; b > 0 && c < 64; b = m1.body_parentid[b], c++) if (b === h) { inHand = true; break; }
        if (!inHand || (m1.geom_contype[g] === 0 && m1.geom_conaffinity[g] === 0)) continue;
        const vx = d1.geom_xpos[3 * g] - d1.xpos[3 * h], vy = d1.geom_xpos[3 * g + 1] - d1.xpos[3 * h + 1], vz = d1.geom_xpos[3 * g + 2] - d1.xpos[3 * h + 2];
        const dist = Math.hypot(vx, vy, vz), reach = dist + m1.geom_rbound[g];
        if (dist > 1e-6 && reach > best) { best = reach; bx = vx * reach / dist; by = vy * reach / dist; bz = vz * reach / dist; }
      }
      const xm = d1.xmat, o = 9 * h;
      if (best > 0.02) handTip[k] = [xm[o] * bx + xm[o + 3] * by + xm[o + 6] * bz, xm[o + 1] * bx + xm[o + 4] * by + xm[o + 7] * bz, xm[o + 2] * bx + xm[o + 5] * by + xm[o + 8] * bz];
    }
  } catch (e) { /* wrist rule alone */ }
  const tipHeight = (k) => {
    const h = hands[k], xm = d1.xmat, t = handTip[k];
    return d1.xpos[3 * h + 2] + xm[9 * h + 6] * t[0] + xm[9 * h + 7] * t[1] + xm[9 * h + 8] * t[2];
  };

  // Source feet/hands/pelvis per frame, from the source's kinematics.
  const FP = new Float64Array(nF * 6), FR = new Float64Array(nF * 18), HP = new Float64Array(nF * 6);
  const AP = cross ? new Float64Array(nF * 3) : sP, AR = cross ? new Float64Array(nF * 9) : sR;
  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n0; i++) jn0[i] = srcNative(f, i);
    placeBody(d0, B0, n0, [sP[3 * f], sP[3 * f + 1], sP[3 * f + 2]], matToQuat(sR.subarray(9 * f, 9 * f + 9)), jn0);
    mj.mj_kinematics(m0, d0);
    const xp = d0.xpos, xm = d0.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) {
        FP[6 * f + 3 * k + j] = xp[3 * feet0[k] + j];
        HP[6 * f + 3 * k + j] = xp[3 * hands0[k] + j];
      }
      if (!cross) for (let j = 0; j < 9; j++) FR[18 * f + 9 * k + j] = xm[9 * feet0[k] + j];
      else for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
        let t = 0;
        for (let e = 0; e < 3; e++) t += xm[9 * feet0[k] + 3 * i + e] * footTurn[k][3 * e + j];
        FR[18 * f + 9 * k + 3 * i + j] = t;
      }
    }
    if (cross) {
      for (let j = 0; j < 3; j++) AP[3 * f + j] = xp[3 * pelvis0 + j];
      for (let j = 0; j < 9; j++) AR[9 * f + j] = xm[9 * pelvis0 + j];
    }
  }

  // Standing phases (foot low and slow in the source); the sideways offset is
  // constant per phase and smoothstep-blended between phases so the foot
  // target never steps.
  const ox = AP[0], oy = AP[1];
  const OFF = new Float64Array(nF * 4), stand = new Uint8Array(nF * 2);
  for (let k = 0; k < 2; k++) {
    for (let f = 0; f < nF; f++) {
      const g = Math.min(nF - 1, f + 1), h = Math.max(0, f - 1);
      const sp = Math.hypot(FP[6 * g + 3 * k] - FP[6 * h + 3 * k], FP[6 * g + 3 * k + 1] - FP[6 * h + 3 * k + 1]) * 50 / Math.max(1, g - h);
      stand[2 * f + k] = FP[6 * f + 3 * k + 2] - a0 < 0.03 && sp < 0.4 ? 1 : 0;
      const lx = AR[9 * f] * ux + AR[9 * f + 1] * uy, ly = AR[9 * f + 3] * ux + AR[9 * f + 4] * uy;
      const ln = Math.hypot(lx, ly) || 1;
      OFF[4 * f + 2 * k] = side[k] * lx / ln;
      OFF[4 * f + 2 * k + 1] = side[k] * ly / ln;
    }
    const phases = [];
    for (let f = 0; f < nF;) {
      if (!stand[2 * f + k]) { f++; continue; }
      let g = f, sx = 0, sy = 0;
      while (g < nF && stand[2 * g + k]) { sx += OFF[4 * g + 2 * k]; sy += OFF[4 * g + 2 * k + 1]; g++; }
      const sn = Math.hypot(sx, sy), scale = sn > 1e-9 ? Math.abs(side[k]) / sn : 0;
      phases.push([f, g, sx * scale, sy * scale]);
      f = g;
    }
    for (let i = 0; i < phases.length; i++) {
      const [f0, g0, cx, cy] = phases[i], next = phases[i + 1];
      for (let h = i === 0 ? 0 : f0; h < g0; h++) { OFF[4 * h + 2 * k] = cx; OFF[4 * h + 2 * k + 1] = cy; }
      for (let h = g0, end = next ? next[0] : nF; h < end; h++) {
        const t = next ? (h - g0 + 1) / (end - g0 + 1) : 0, w = t * t * (3 - 2 * t);
        OFF[4 * h + 2 * k] = cx + w * ((next ? next[2] : cx) - cx);
        OFF[4 * h + 2 * k + 1] = cy + w * ((next ? next[3] : cy) - cy);
      }
    }
  }
  let offsetStep = 0;
  for (let f = 1; f < nF; f++) for (let k = 0; k < 2; k++)
    offsetStep = Math.max(offsetStep, Math.hypot(OFF[4 * f + 2 * k] - OFF[4 * f - 4 + 2 * k], OFF[4 * f + 2 * k + 1] - OFF[4 * f - 3 + 2 * k]));

  // Row layout: feet pos (0-5), feet rot (6-11), pelvis xy (12-13), pelvis
  // rot (14-16), hands pos (17-22), hand far-end heights (23-24), clearance.
  const P = new Float32Array(nF * 3), Rm = new Float32Array(nF * 9);
  const Q = cross ? new Float32Array(nF * J) : new Float32Array(clip.q0);
  const QN = new Float64Array(nF * n);
  const lo = B.jnt_lo, hi = B.jnt_hi;
  const M0 = 25, M = M0 + (sc ? SELF.rows : 0);
  const res = new Float64Array(M), res1 = new Float64Array(M), wt = new Float64Array(M);
  const Jac = new Float64Array(M * nv);
  const A = new Float64Array(nv * nv), bv = new Float64Array(nv);
  const tgt = new Float64Array(M), Rt = new Float64Array(9);
  const pos = [0, 0, 0], off = new Float64Array(n);
  let quat = [1, 0, 0, 0], worst = 0, slide = 0, slideN = 0;
  const cur = new Float64Array(n), qref = new Float64Array(n), wq = new Float64Array(n);
  const legBodies = new Set();
  for (const b of feet) for (let x = b; x !== root && x > 0; x = G.bodies[x].parent) legBodies.add(x);
  const isLeg = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    isLeg[i] = legBodies.has(m1.jnt_bodyid[engine.nat[i]]) ? 1 : 0;
    wq[i] = isLeg[i] ? W.leg : W.rest;
  }
  const IT = Math.max((engine.ikIterations | 0) || 1, cross ? 2 : 1), IT0 = cross ? 30 : 8;

  const residuals = (out, f) => {
    const xp = d1.xpos, xm = d1.xmat;
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 3; j++) {
        out[3 * k + j] = tgt[3 * k + j] - xp[3 * feet[k] + j];
        out[17 + 3 * k + j] = tgt[17 + 3 * k + j] - xp[3 * hands[k] + j];
      }
      attitudeError(xm, 9 * feet[k], FR, 18 * f + 9 * k, out, 6 + 3 * k);
    }
    out[12] = tgt[12] - xp[3 * pelvis];
    out[13] = tgt[13] - xp[3 * pelvis + 1];
    for (let k = 0; k < 2; k++) out[23 + k] = handTip[k] ? HAND.min - tipHeight(k) : 0;
    attitudeError(xm, 9 * pelvis, Rt, 0, out, 14);
    if (sc) for (let j = 0; j < SELF.rows; j++) {
      const a = sc.act[j];
      out[M0 + j] = a && a.on ? a.goal - selfSeparation(a) : 0;
    }
  };

  for (let f = 0; f < nF; f++) {
    for (let i = 0; i < n; i++) {
      qref[i] = nativeOf(sQ, f, i);
      cur[i] = Math.min(hi[i], Math.max(lo[i], qref[i] + off[i]));
    }
    for (let j = 0; j < 9; j++) Rt[j] = AR[9 * f + j];
    const px = ox + lam * (AP[3 * f] - ox), py = oy + lam * (AP[3 * f + 1] - oy);
    const rootZ = (g) => (cross ? hRoot1 + lam * (AP[3 * g + 2] - hPel0) : clip.p[3 * g + 2]);
    if (f === 0) { pos[0] = px; pos[1] = py; pos[2] = rootZ(0); }
    else {
      pos[0] += px - (ox + lam * (AP[3 * f - 3] - ox));
      pos[1] += py - (oy + lam * (AP[3 * f - 2] - oy));
      pos[2] += rootZ(f) - rootZ(f - 1);
    }
    if (f === 0 || !cross) quat = matToQuat(Rt);
    for (let k = 0; k < 2; k++) {
      tgt[3 * k] = ox + lam * (FP[6 * f + 3 * k] - ox) + OFF[4 * f + 2 * k];
      tgt[3 * k + 1] = oy + lam * (FP[6 * f + 3 * k + 1] - oy) + OFF[4 * f + 2 * k + 1];
      tgt[3 * k + 2] = a1 + lam * (FP[6 * f + 3 * k + 2] - a0);
      for (let j = 0; j < 3; j++) { wt[3 * k + j] = W.foot; wt[6 + 3 * k + j] = W.footRot; }
    }
    tgt[12] = px; tgt[13] = py;
    wt[12] = wt[13] = W.pelvisXY;
    wt[14] = wt[15] = wt[16] = W.pelvisRot;
    // Floor rules for the hands are decided once per frame on the source's
    // angles (not on the iterate, which would switch itself off).
    for (let i = 0; i < n; i++) jn[i] = Math.min(hi[i], Math.max(lo[i], qref[i]));
    place(d1, pos, quat, jn); mj.mj_kinematics(m1, d1);
    const lowWrist = [d1.xpos[3 * hands[0] + 2] < HAND.min, d1.xpos[3 * hands[1] + 2] < HAND.min];
    const lowEnd = [!!handTip[0] && tipHeight(0) < HAND.min, !!handTip[1] && tipHeight(1) < HAND.min];
    const floorShare = [0, 0];
    if (sc) selectSelfRows(f);
    const nIt = f === 0 ? IT0 : (sc && sc.act.length ? Math.max(IT, 2) : IT);
    for (let it = 0; it < nIt; it++) {
      place(d1, pos, quat, cur); mj.mj_kinematics(m1, d1);
      for (let k = 0; k < 2; k++) {
        const z0 = HP[6 * f + 3 * k + 2];
        const g = Math.min(1, Math.max(0, (HAND.off - z0) / (HAND.off - HAND.on)));
        const w = g * g * (3 - 2 * g);
        tgt[17 + 3 * k] = ox + lam * (HP[6 * f + 3 * k] - ox);
        tgt[17 + 3 * k + 1] = oy + lam * (HP[6 * f + 3 * k + 1] - oy);
        // Two rules share the wrist height row and fade into each other:
        // "rests on the floor in the source" and "stays off the floor".
        tgt[17 + 3 * k + 2] = lowWrist[k] ? w * Math.max(HAND.min, z0) + (1 - w) * HAND.min : Math.max(HAND.min, z0);
        wt[17 + 3 * k] = wt[17 + 3 * k + 1] = 0.3 * w * W.hand;
        wt[17 + 3 * k + 2] = w * W.hand + (lowWrist[k] ? (1 - w) * W.floor : 0);
        wt[23 + k] = lowEnd[k] ? (1 - w) * W.floor : 0;
        floorShare[k] = lowWrist[k] ? 1 - w : 0;
      }
      if (sc) {
        if (sc.act.length) updateSelfRows();
        for (let j = 0; j < SELF.rows; j++) {
          const a = sc.act[j];
          wt[M0 + j] = a && a.on ? (a.pull ? Math.min(a.w, W.selfHold) : a.w) : 0;
        }
      }
      residuals(res, f);
      // Jacobian: root translation/rotation closed form, joints by finite
      // differences of the kinematics.
      Jac.fill(0);
      const xp = d1.xpos, rx = xp[3 * root], ry = xp[3 * root + 1], rz = xp[3 * root + 2];
      for (const [row, b] of [[0, feet[0]], [3, feet[1]], [17, hands[0]], [20, hands[1]]]) {
        const dx = xp[3 * b] - rx, dy = xp[3 * b + 1] - ry, dz = xp[3 * b + 2] - rz;
        for (let j = 0; j < 3; j++) Jac[(row + j) * nv + j] = 1;
        Jac[row * nv + 4] = dz; Jac[row * nv + 5] = -dy;
        Jac[(row + 1) * nv + 3] = -dz; Jac[(row + 1) * nv + 5] = dx;
        Jac[(row + 2) * nv + 3] = dy; Jac[(row + 2) * nv + 4] = -dx;
      }
      Jac[12 * nv] = 1; Jac[13 * nv + 1] = 1;
      for (let k = 0; k < 2; k++) if (wt[23 + k]) {
        const h = hands[k], xm = d1.xmat, t = handTip[k], o = (23 + k) * nv;
        const dx = xp[3 * h] + xm[9 * h] * t[0] + xm[9 * h + 1] * t[1] + xm[9 * h + 2] * t[2] - rx;
        const dy = xp[3 * h + 1] + xm[9 * h + 3] * t[0] + xm[9 * h + 4] * t[1] + xm[9 * h + 5] * t[2] - ry;
        Jac[o + 2] = 1; Jac[o + 3] = dy; Jac[o + 4] = -dx;
      }
      if (pelvis !== root) {
        const dx = xp[3 * pelvis] - rx, dy = xp[3 * pelvis + 1] - ry, dz = xp[3 * pelvis + 2] - rz;
        Jac[12 * nv + 4] = dz; Jac[12 * nv + 5] = -dy;
        Jac[13 * nv + 3] = -dz; Jac[13 * nv + 5] = dx;
      }
      for (const row of [6, 9, 14]) for (let j = 0; j < 3; j++) Jac[(row + j) * nv + 3 + j] = 1;
      const qp = d1.qpos;
      const armsToo = wt[17] > 0 || wt[19] > 0 || wt[20] > 0 || wt[22] > 0 || wt[23] > 0 || wt[24] > 0 || (!!sc && sc.act.length > 0);
      for (let i = 0; i < n; i++) {
        if (!isLeg[i] && !armsToo) continue;
        const adr = B.qadr[i], keep = qp[adr];
        qp[adr] = keep + FD_EPS;
        mj.mj_kinematics(m1, d1);
        residuals(res1, f);
        qp[adr] = keep;
        for (let r = 0; r < M0; r++) Jac[r * nv + 6 + i] = (res[r] - res1[r]) / FD_EPS;
        if (sc && sc.armJ[i]) for (let r = M0; r < M; r++) Jac[r * nv + 6 + i] = (res[r] - res1[r]) / FD_EPS;
      }
      // The "off the floor" rows are answered by waist and arms only: with
      // root/legs in them the cheapest answer lifted the whole body.
      for (let k = 0; k < 2; k++) {
        const keepW = 1 - floorShare[k];
        for (const [row, f0] of [[17 + 3 * k + 2, keepW], [23 + k, 0]]) {
          if (f0 === 1) continue;
          for (let a = 0; a < 6; a++) Jac[row * nv + a] *= f0;
          for (let i = 0; i < n; i++) if (isLeg[i]) Jac[row * nv + 6 + i] *= f0;
        }
      }
      A.fill(0); bv.fill(0);
      for (let r = 0; r < M; r++) {
        const w2 = wt[r] * wt[r];
        if (!w2) continue;
        const o = r * nv, e = res[r];
        for (let a = 0; a < nv; a++) {
          const ja = Jac[o + a];
          if (!ja) continue;
          bv[a] += w2 * ja * e;
          for (let b2 = 0; b2 <= a; b2++) A[a * nv + b2] += w2 * ja * Jac[o + b2];
        }
      }
      for (let i = 0; i < n; i++) {
        const w2 = wq[i] * wq[i];
        A[(6 + i) * nv + 6 + i] += w2;
        bv[6 + i] += w2 * (qref[i] - cur[i]);
      }
      // Released arms leave the source's angles slowly (no one-frame snap),
      // unless that arm's hand has a floor rule needing the fast answer.
      if (sc) for (let i = 0; i < n; i++) {
        const k = sc.armJ[i] - 1;
        if (k >= 0 && !(wt[17 + 3 * k] > 0 || wt[19 + 3 * k] > 0 || wt[23 + k] > 0))
          A[(6 + i) * nv + 6 + i] += W.selfSlow * W.selfSlow;
      }
      for (let a = 0; a < nv; a++) {
        A[a * nv + a] += MU;
        for (let b2 = 0; b2 < a; b2++) A[b2 * nv + a] = A[a * nv + b2];
      }
      solveSPD(A, bv, nv);
      for (let j = 0; j < 3; j++) pos[j] += Math.max(-0.2, Math.min(0.2, bv[j]));
      quat = quatMul(rotVecToQuat([bv[3], bv[4], bv[5]]), quat);
      const qn = Math.hypot(quat[0], quat[1], quat[2], quat[3]);
      quat = quat.map((x) => x / qn);
      for (let i = 0; i < n; i++)
        cur[i] = Math.min(hi[i], Math.max(lo[i], cur[i] + Math.max(-0.5, Math.min(0.5, bv[6 + i]))));
    }
    place(d1, pos, quat, cur); mj.mj_kinematics(m1, d1);
    residuals(res, f);
    if (sc && sc.near.length && engine.selfMeasure) {
      let deep = 0;
      for (let j = 0; j < sc.near.length; j += 3) {
        const k = pairDist(m1, d1, sc.near[j], sc.near[j + 1], SELF.far);
        if (k && k[0] - sc.near[j + 2] < deep) deep = k[0] - sc.near[j + 2];
      }
      if (deep < -0.005) sc.framesAfter++;
      if (deep < sc.after) sc.after = deep;
    }
    if (sc) for (const a of sc.act) if (sc.held[a.i] === 3 && !a.on) sc.held[a.i] = 0;
    if (sc) for (const a of sc.act) if (a.now) {
      sc.dir[3 * a.i] = a.now[0]; sc.dir[3 * a.i + 1] = a.now[1]; sc.dir[3 * a.i + 2] = a.now[2];
    }
    if (sc && f) for (let i = 0; i < n; i++)
      if (sc.armJ[i]) sc.rate = Math.max(sc.rate, Math.abs(cur[i] - qref[i] - off[i]));
    const xm = d1.xmat;
    for (let j = 0; j < 3; j++) P[3 * f + j] = pos[j];
    for (let j = 0; j < 9; j++) Rm[9 * f + j] = xm[9 * root + j];
    for (let i = 0; i < n; i++) {
      QN[f * n + i] = cur[i];
      off[i] = cur[i] - qref[i];
      const s = slotOf[i];
      if (s >= 0) Q[J * f + s] = (cur[i] - tr.offset[s]) * tr.sign[s];
    }
    for (let k = 0; k < 2; k++) {
      const e = Math.hypot(res[3 * k], res[3 * k + 1], res[3 * k + 2]);
      worst = Math.max(worst, e);
      if (f && stand[2 * f + k] && stand[2 * f - 2 + k]) {
        slide += Math.hypot(clip.ikFoot[3 * k] - d1.xpos[3 * feet[k]], clip.ikFoot[3 * k + 1] - d1.xpos[3 * feet[k] + 1]);
        slideN++;
      }
    }
    clip.ikFoot = [d1.xpos[3 * feet[0]], d1.xpos[3 * feet[0] + 1], 0, d1.xpos[3 * feet[1]], d1.xpos[3 * feet[1] + 1], 0];
  }

  // Velocities by central differences at 50 Hz; root angular velocity in the
  // world frame.
  const V = new Float32Array(nF * 3), Wm = new Float32Array(nF * 3), QD = new Float32Array(nF * J);
  const e3 = [0, 0, 0];
  for (let f = 0; f < nF; f++) {
    const a = Math.max(0, f - 1), b = Math.min(nF - 1, f + 1), k = 50 / Math.max(1, b - a);
    for (let j = 0; j < 3; j++) V[3 * f + j] = (P[3 * b + j] - P[3 * a + j]) * k;
    for (let s = 0; s < J; s++) QD[J * f + s] = (Q[J * b + s] - Q[J * a + s]) * k;
    attitudeError(Rm, 9 * a, Rm, 9 * b, e3, 0);
    for (let j = 0; j < 3; j++) Wm[3 * f + j] = e3[j] * k;
  }
  clip.p = P; clip.R = Rm; clip.v = V; clip.w = Wm; clip.q = Q; clip.qd = QD;
  const q0 = matToQuat(Rm.subarray(0, 9)), R0 = Rm;
  clip.qpos0 = [P[0], P[1], P[2], q0[0], q0[1], q0[2], q0[3]];
  clip.qvel0 = [V[0], V[1], V[2],
    R0[0] * Wm[0] + R0[3] * Wm[1] + R0[6] * Wm[2],
    R0[1] * Wm[0] + R0[4] * Wm[1] + R0[7] * Wm[2],
    R0[2] * Wm[0] + R0[5] * Wm[1] + R0[8] * Wm[2]];
  for (let i = 0; i < n; i++) {
    clip.qpos0.push(QN[i]);
    clip.qvel0.push((QN[Math.min(nF - 1, 1) * n + i] - QN[i]) * 50);
  }
  delete clip.ikFoot;
  if (distBuf) { try { distBuf.delete(); } catch (e) { /* freed with the module */ } }
  return {
    ms: clock() - tStart, frames: nF, lam, worstFootError: worst,
    standSlidePerFrame: slideN ? slide / slideN : 0, side, offsetStep, flatHeights,
    handEnds: handTip, from: cross ? B0.body : null,
    self: sc ? { pairs: sc.n, leftOut: sc.left, frames: sc.frames, before: sc.before, after: sc.after, framesBefore: sc.framesBefore, framesAfter: sc.framesAfter, offsetStep: sc.rate } : null,
  };
}
