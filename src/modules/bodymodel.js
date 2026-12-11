// Rebuilding a robot with changed proportions: one linear map per body applied
// to positions, inertials, joint anchors and collision shapes; the policy's
// 27-number description per joint; and the tracked-link kinematic tables.
// Pure math, no DOM, so the same code runs under Node for validation.

import {
  matMul, matVec, transpose, quatToMat, matToQuat, axisAngleMat, poseAfter,
  eigSym3, IDENT,
} from './kinematics.js';

const vec3 = (a, i) => [a[3 * i], a[3 * i + 1], a[3 * i + 2]];
const vec4 = (a, i) => [a[4 * i], a[4 * i + 1], a[4 * i + 2], a[4 * i + 3]];
const column = (R, i) => [R[i], R[3 + i], R[6 + i]];
const vnorm = (v) => Math.hypot(v[0], v[1], v[2]);
const det3 = (M) =>
  M[0] * (M[4] * M[8] - M[5] * M[7]) - M[1] * (M[3] * M[8] - M[5] * M[6]) + M[2] * (M[3] * M[7] - M[4] * M[6]);

const LIMBS = ['thigh', 'shank', 'upper_arm', 'forearm_hand'];

export function identityRatios() {
  const ones = () => ({ thigh: 1, shank: 1, upper_arm: 1, forearm_hand: 1 });
  return {
    len: ones(), thick: ones(),
    foot: { x: 1, y: 1, z: 1 }, torso: 1, hip_w: 1, shoulder_w: 1,
    mass: { torso: 1, thigh: 1, shank: 1, foot: 1, upper_arm: 1, forearm_hand: 1 },
  };
}

export function sameGeometry(q) {
  const near1 = (x) => Math.abs(x - 1) < 1e-12;
  return LIMBS.every((k) => near1(q.len[k]) && near1(q.thick[k])) &&
    near1(q.foot.x) && near1(q.foot.y) && near1(q.foot.z) &&
    near1(q.torso) && near1(q.hip_w) && near1(q.shoulder_w);
}

// One stretch matrix per body, in the body's own frame.
export function bodyMaps(G, q) {
  return G.bodies.map((b) => {
    if (!b.robot) return IDENT;
    if (b.group === 'torso') return [1, 0, 0, 0, 1, 0, 0, 0, q.torso];
    if (b.group === 'foot') return [q.foot.x, 0, 0, 0, q.foot.y, 0, 0, 0, q.foot.z];
    const u = G.axes[b.side][b.group];
    const lam = q.len[b.group];
    const tau = G.ref[b.side].thick[b.group] ? q.thick[b.group] : 1;
    const S = new Array(9);
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++)
        S[3 * i + j] = lam * u[i] * u[j] + tau * ((i === j ? 1 : 0) - u[i] * u[j]);
    return S;
  });
}

// All @placeholder@ values for the MJCF template of a reshaped body.
export function bodyValues(G, q) {
  const B = G.bodies, base = G.base, T = G.geom_types;
  const V = {}, S = bodyMaps(G, q);
  const toLocal = (b, v) => matVec(transpose(B[b].R), matVec(S[b], matVec(B[b].R, v)));

  for (const b of B) {
    const key = `b${b.id}.pos`;
    if (!(key in base)) continue;
    const p = b.parent;
    if (!b.robot || p === 0 || !B[p].robot) {
      V[key] = base[key];
    } else {
      const dw = matVec(B[p].R, base[key]);
      const dn = matVec(S[p], dw);
      if (G.first_hip.includes(b.id)) dn[1] = q.hip_w * dw[1];
      else if (G.first_sh.includes(b.id)) dn[1] = q.shoulder_w * dw[1];
      V[key] = matVec(transpose(B[p].R), dn);
    }
    if (!b.robot) {
      for (const k of ['ipos', 'iquat', 'mass', 'inertia']) V[`b${b.id}.${k}`] = base[`b${b.id}.${k}`];
      continue;
    }
    // Inertial: scale the mass by the group ratio and deform the distribution
    // with the same linear map, then re-diagonalise in the body frame.
    const mass = base[`b${b.id}.mass`][0];
    const I = base[`b${b.id}.inertia`];
    const fac = q.mass[b.group], Sb = S[b.id];
    const Ri = matMul(b.R, quatToMat(base[`b${b.id}.iquat`]));
    const Iw = matMul(matMul(Ri, [I[0], 0, 0, 0, I[1], 0, 0, 0, I[2]]), transpose(Ri));
    let m2 = 0, Iw2 = Iw;
    if (mass > 0) {
      const h = (Iw[0] + Iw[4] + Iw[8]) / 2;
      const Sig = Iw.map((x, k) => ((k % 4 === 0 ? h : 0) - x) / mass);
      const Sig2 = matMul(matMul(Sb, Sig), transpose(Sb));
      const t2 = Sig2[0] + Sig2[4] + Sig2[8];
      m2 = mass * fac;
      Iw2 = Sig2.map((x, k) => m2 * ((k % 4 === 0 ? t2 : 0) - x));
    }
    const Il = matMul(matMul(transpose(b.R), Iw2), b.R);
    const sym = Il.map((x, k) => 0.5 * (x + Il[3 * (k % 3) + Math.floor(k / 3)]));
    const eig = eigSym3(sym);
    const E = eig.V;
    if (det3(E) < 0) { E[0] = -E[0]; E[3] = -E[3]; E[6] = -E[6]; }
    V[`b${b.id}.mass`] = [m2];
    V[`b${b.id}.ipos`] = toLocal(b.id, base[`b${b.id}.ipos`]);
    V[`b${b.id}.inertia`] = eig.values.map((x) => Math.max(x, 0));
    V[`b${b.id}.iquat`] = matToQuat(E);
  }

  for (const j of G.joints)
    V[`j${j.id}.pos`] = B[j.body].robot ? toLocal(j.body, base[`j${j.id}.pos`]) : base[`j${j.id}.pos`];

  for (const g of G.geoms) {
    const b = B[g.body], Sb = S[g.body], R = g.R;
    if (g.type === T.mesh) {
      const v = base[`g${g.id}.vertex`];
      if (!b.robot) {
        V[`g${g.id}.pos`] = base[`g${g.id}.pos`];
        V[`g${g.id}.vertex`] = v;
        continue;
      }
      const A = matMul(matMul(transpose(R), Sb), R);
      const out = new Array(v.length);
      for (let k = 0; k < v.length; k += 3) {
        out[k] = A[0] * v[k] + A[1] * v[k + 1] + A[2] * v[k + 2];
        out[k + 1] = A[3] * v[k] + A[4] * v[k + 1] + A[5] * v[k + 2];
        out[k + 2] = A[6] * v[k] + A[7] * v[k + 1] + A[8] * v[k + 2];
      }
      V[`g${g.id}.pos`] = toLocal(g.body, base[`g${g.id}.pos`]);
      V[`g${g.id}.vertex`] = out;
      continue;
    }
    const s = base[`g${g.id}.size`].slice();
    if (!b.robot) {
      V[`g${g.id}.pos`] = base[`g${g.id}.pos`];
      V[`g${g.id}.size`] = s;
      continue;
    }
    V[`g${g.id}.pos`] = toLocal(g.body, base[`g${g.id}.pos`]);
    const round = g.type === T.capsule || g.type === T.cylinder;
    if (LIMBS.includes(b.group)) {
      const u = G.axes[b.side][b.group];
      const lam = q.len[b.group];
      const tau = G.ref[b.side].thick[b.group] ? q.thick[b.group] : 1;
      const z = column(R, 2);
      const aligned = round && Math.abs(z[0] * u[0] + z[1] * u[1] + z[2] * u[2]) >= G.align_cos;
      if (aligned) {
        const r = s[0], h = s[1];
        s[0] = tau * r;
        s[1] = g.type === T.capsule ? Math.max(lam * (h + r) - tau * r, 1e-4) : lam * h;
      } else {
        s[0] *= tau; s[1] *= tau; s[2] *= tau;
      }
    } else if (g.type === T.sphere) {
      s[0] *= Math.cbrt(Math.abs(det3(Sb)));
    } else if (g.type === T.box || g.type === T.ellipsoid) {
      for (let i = 0; i < 3; i++) s[i] *= vnorm(matVec(Sb, column(R, i)));
    } else if (round) {
      s[1] *= vnorm(matVec(Sb, column(R, 2)));
      s[0] *= Math.sqrt(vnorm(matVec(Sb, column(R, 0))) * vnorm(matVec(Sb, column(R, 1))));
    } else {
      throw new Error('collision shape type ' + g.type + ' cannot be stretched yet');
    }
    V[`g${g.id}.size`] = s;
  }
  return V;
}

export function fillTemplate(template, values) {
  return template.replace(/@([^@"]+)@/g, (_, k) => {
    const v = values[k];
    if (!v) throw new Error('no value for ' + k);
    return v.map((x) => (Number.isInteger(x) ? x.toFixed(1) : String(x))).join(' ');
  });
}

// ---- the policy's body description from a compiled model ----
// P: { nat, tr, q0n, root, pelvis, slotNames, baseDesc, motors, const }
export function bodyDesc(mj, model, data, P) {
  const NS = 29, nb = model.nbody, par = model.body_parentid;
  const qpos = data.qpos, trn = P.tr;
  qpos.set(model.qpos0);
  for (let j = 0; j < model.njnt; j++)
    if (model.jnt_type[j] === 0) qpos.set([0, 0, 0, 1, 0, 0, 0], model.jnt_qposadr[j]);
  for (let i = 0; i < P.nat.length; i++) qpos[model.jnt_qposadr[P.nat[i]]] = P.q0n[i];
  const slots = [], nat = {};
  for (let s = 0; s < NS; s++)
    if (trn.mask[s]) { slots.push(s); nat[s] = P.nat[trn.index[s]]; }
  for (const s of slots) qpos[model.jnt_qposadr[nat[s]]] = trn.offset[s];
  mj.mj_forward(model, data);

  const isAbove = (a, b) => {
    let k = b;
    for (;;) {
      if (k === a) return true;
      if (k === 0) return false;
      k = par[k];
    }
  };
  const robot = [];
  for (let b = 0; b < nb; b++) robot.push(isAbove(P.root, b));

  const { xanchor, xaxis, xipos, ximat, geom_xpos: gx } = data;
  const mass = model.body_mass, inertia = model.body_inertia;
  const jb = model.jnt_bodyid, gb = model.geom_bodyid, rb = model.geom_rbound, ng = model.ngeom;

  const jointCentre = (side, prefix) => {
    const ids = slots.filter((s) => P.slotNames[s].startsWith(`${side}_${prefix}`)).map((s) => nat[s]);
    if (!ids.length) throw new Error(`no mapped ${side} ${prefix} joint`);
    const c = [0, 0, 0];
    for (const j of ids) for (let k = 0; k < 3; k++) c[k] += xanchor[3 * j + k] / ids.length;
    return c;
  };
  const hipL = jointCentre('left', 'hip_'), hipR = jointCentre('right', 'hip_');
  const ankL = jointCentre('left', 'ankle_'), ankR = jointCentre('right', 'ankle_');
  const mid = [0.5 * (hipL[0] + hipR[0]), 0.5 * (hipL[1] + hipR[1]), 0.5 * (hipL[2] + hipR[2])];
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  const L = 0.5 * (dist(hipL, ankL) + dist(hipR, ankR));
  let M = 0;
  for (let b = 0; b < nb; b++) if (robot[b]) M += mass[b];

  const C = P.const;
  const out = Float32Array.from(P.baseDesc);
  const MgL = M * C.G * L;
  for (const s of slots) {
    const j = nat[s], bj = jb[j];
    const inv = isAbove(bj, P.pelvis);
    const sg = trn.sign[s] * (inv ? -1 : 1);
    const p = vec3(xanchor, j);
    const a = [sg * xaxis[3 * j], sg * xaxis[3 * j + 1], sg * xaxis[3 * j + 2]];
    const far = [];
    for (let b = 0; b < nb; b++)
      if (robot[b] && (inv ? !isAbove(bj, b) : isAbove(bj, b))) far.push(b);
    let msum = 0, cx = 0, cy = 0, cz = 0, I = 0, reach = 0;
    for (const b of far) {
      msum += mass[b];
      cx += mass[b] * xipos[3 * b];
      cy += mass[b] * xipos[3 * b + 1];
      cz += mass[b] * xipos[3 * b + 2];
    }
    const den = Math.max(msum, 1e-9);
    cx /= den; cy /= den; cz /= den;
    const perp2 = (x, y, z) => {
      const t = x * a[0] + y * a[1] + z * a[2];
      return (x - t * a[0]) ** 2 + (y - t * a[1]) ** 2 + (z - t * a[2]) ** 2;
    };
    const isFar = new Uint8Array(nb);
    for (const b of far) isFar[b] = 1;
    for (const b of far) {
      const R = ximat.subarray(9 * b, 9 * b + 9);
      const ra = [
        R[0] * a[0] + R[3] * a[1] + R[6] * a[2],
        R[1] * a[0] + R[4] * a[1] + R[7] * a[2],
        R[2] * a[0] + R[5] * a[1] + R[8] * a[2],
      ];
      I += inertia[3 * b] * ra[0] * ra[0] + inertia[3 * b + 1] * ra[1] * ra[1] + inertia[3 * b + 2] * ra[2] * ra[2] +
        mass[b] * perp2(xipos[3 * b] - p[0], xipos[3 * b + 1] - p[1], xipos[3 * b + 2] - p[2]);
    }
    for (let g = 0; g < ng; g++)
      if (isFar[gb[g]])
        reach = Math.max(reach, Math.hypot(gx[3 * g] - p[0], gx[3 * g + 1] - p[1], gx[3 * g + 2] - p[2]) + rb[g]);
    const mo = P.motors[s], row = 27 * s;
    out[row] = (p[0] - mid[0]) / L;
    out[row + 1] = (p[1] - mid[1]) / L;
    out[row + 2] = (p[2] - mid[2]) / L;
    out[row + 3] = a[0]; out[row + 4] = a[1]; out[row + 5] = a[2];
    out[row + 8] = Math.log10(mo.tau / MgL / C.REF_TAU);
    out[row + 11] = mo.arm + I > 0 ? mo.arm / (mo.arm + I) : 0;
    out[row + 16] = Math.log10(mo.kp / MgL / C.REF_KP);
    out[row + 17] = Math.log10((mo.kd + mo.damp) / mo.kp / C.REF_TD);
    out[row + 19] = M / C.MASS_SCALE - 1;
    out[row + 20] = L / C.REF_LEG - 1;
    out[row + 23] = msum / M;
    out[row + 24] = Math.sqrt(perp2(cx - p[0], cy - p[1], cz - p[2])) / L;
    out[row + 25] = I / (M * L * L);
    out[row + 26] = reach / L;
  }
  return { desc: out, L, M };
}

// ---- kinematic tables of the tracked links ----
// P: { tracked, nat, tr, q0n, depth }
export function kinTables(model, P) {
  const jadr = model.body_jntadr, jnum = model.body_jntnum, par = model.body_parentid;
  const bpos = model.body_pos, bquat = model.body_quat;
  const jtype = model.jnt_type, jaxis = model.jnt_axis;
  const nativeOf = new Map(P.nat.map((j, i) => [j, i]));
  const slotOf = new Map();
  for (let s = 0; s < 29; s++) if (P.tr.mask[s]) slotOf.set(P.tr.index[s], s);
  const roles = P.tracked.length, D = P.depth;
  const T = {
    k_cols: new BigInt64Array(roles * D),
    k_sign: new Float32Array(roles * D),
    k_offset: new Float32Array(roles * D),
    k_pos: new Float32Array(roles * D * 3),
    k_rot: new Float32Array(roles * D * 9),
    k_axis: new Float32Array(roles * D * 3),
    k_fpos: new Float32Array(roles * 3),
    k_frot: new Float32Array(roles * 9),
  };
  P.tracked.forEach((tb, r) => {
    // Welded bodies below the tracked link accumulate into the final offset.
    let b = tb, pos = [0, 0, 0], quat = [1, 0, 0, 0];
    while (jnum[b] === 0 && b !== 0) {
      ({ p: pos, q: quat } = poseAfter(vec3(bpos, b), vec4(bquat, b), pos, quat));
      b = par[b];
    }
    const chain = [];
    while (b) {
      const j = jadr[b];
      if (jnum[b] === 0) {
        const c = chain[chain.length - 1];
        const merged = poseAfter(vec3(bpos, b), vec4(bquat, b), c.pos, c.quat);
        c.pos = merged.p; c.quat = merged.q;
        b = par[b];
        continue;
      }
      if (jtype[j] === 0) break;
      if (jnum[b] !== 1 || jtype[j] !== 3) throw new Error('a tracked path needs a single hinge per link');
      const i = nativeOf.get(j), slot = slotOf.get(i);
      chain.push({
        slot: slot || 0,
        sign: slot !== undefined ? P.tr.sign[slot] : 0,
        offset: slot !== undefined ? P.tr.offset[slot] : P.q0n[i],
        pos: vec3(bpos, b), quat: vec4(bquat, b), axis: vec3(jaxis, j),
      });
      b = par[b];
    }
    if (!b) throw new Error('no free root above a tracked link');
    chain.reverse();
    if (chain.length > D) throw new Error('a tracked path is deeper than the exported graph allows');
    for (let lv = 0; lv < D; lv++) {
      const c = chain[lv] || { slot: 0, sign: 0, offset: 0, pos: [0, 0, 0], quat: [1, 0, 0, 0], axis: [1, 0, 0] };
      const k = r * D + lv;
      T.k_cols[k] = BigInt(c.slot);
      T.k_sign[k] = c.sign;
      T.k_offset[k] = c.offset;
      T.k_pos.set(c.pos, 3 * k);
      T.k_rot.set(quatToMat(c.quat), 9 * k);
      T.k_axis.set(c.axis, 3 * k);
    }
    T.k_fpos.set(pos, 3 * r);
    T.k_frot.set(quatToMat(quat), 9 * r);
  });
  T.roles = roles;
  T.depth = D;
  return T;
}

// World pose of one tracked link for root (p,R) and canonical joint angles q.
export function fkRole(T, role, p, R, q, anchors) {
  const D = T.depth;
  let P = p.slice(), Rm = Array.from(R);
  for (let lv = 0; lv < D; lv++) {
    const k = role * D + lv;
    const ang = q[Number(T.k_cols[k])] * T.k_sign[k] + T.k_offset[k];
    const o = matVec(Rm, vec3(T.k_pos, k));
    P = [P[0] + o[0], P[1] + o[1], P[2] + o[2]];
    Rm = matMul(matMul(Rm, Array.from(T.k_rot.subarray(9 * k, 9 * k + 9))), axisAngleMat(vec3(T.k_axis, k), ang));
    if (anchors) anchors.push(P);
  }
  const f = matVec(Rm, vec3(T.k_fpos, role));
  return {
    p: [P[0] + f[0], P[1] + f[1], P[2] + f[2]],
    R: matMul(Rm, Array.from(T.k_frot.subarray(9 * role, 9 * role + 9))),
  };
}

// Pelvis-frame origin: hip midpoint minus the slot-0 link origin, at zero pose.
export function hipOffset(T, C) {
  const zero = new Float32Array(29), D = T.depth, cen = [];
  for (const [role, lo] of [[3, 0], [6, 6]]) {
    const an = [];
    fkRole(T, role, [0, 0, 0], IDENT, zero, an);
    const c = [0, 0, 0];
    let n = 0;
    for (let lv = 0; lv < D; lv++) {
      const k = role * D + lv, s = Number(T.k_cols[k]);
      if (T.k_sign[k] !== 0 && s >= lo && s < lo + 3) {
        n++;
        for (let i = 0; i < 3; i++) c[i] += an[lv][i];
      }
    }
    if (!n) throw new Error('no mapped hip joint on the path to a foot');
    cen.push(c.map((x) => x / n));
  }
  const r0 = fkRole(T, 0, [0, 0, 0], IDENT, zero);
  const Rp = matMul(r0.R, Array.from(C));
  return matVec(transpose(Rp), [
    0.5 * (cen[0][0] + cen[1][0]) - r0.p[0],
    0.5 * (cen[0][1] + cen[1][1]) - r0.p[1],
    0.5 * (cen[0][2] + cen[1][2]) - r0.p[2],
  ]);
}
