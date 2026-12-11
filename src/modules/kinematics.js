// Small linear-algebra helpers plus the body-coordinate math shared by the
// preview renderer, the live engine and the exporter. Row-major 3x3 matrices
// are plain 9-number arrays; quaternions are [w,x,y,z].

const GRAV = 9.81;

export function decodeBytes(b64) {
  if (typeof atob === 'function') {
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return new Uint8Array(Buffer.from(b64, 'base64'));
}
export const asF32 = (b64) => new Float32Array(decodeBytes(b64).buffer);
export const asI16 = (b64) => new Int16Array(decodeBytes(b64).buffer);
export const asU16 = (b64) => new Uint16Array(decodeBytes(b64).buffer);

export function matVec(M, v) {
  return [
    M[0] * v[0] + M[1] * v[1] + M[2] * v[2],
    M[3] * v[0] + M[4] * v[1] + M[5] * v[2],
    M[6] * v[0] + M[7] * v[1] + M[8] * v[2],
  ];
}
export function matMul(A, B) {
  const C = new Array(9);
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++)
      C[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
  return C;
}
export function transpose(M) {
  return [M[0], M[3], M[6], M[1], M[4], M[7], M[2], M[5], M[8]];
}
export const IDENT = [1, 0, 0, 0, 1, 0, 0, 0, 1];

export function quatToMat(q) {
  let w = q[0], x = q[1], y = q[2], z = q[3];
  const n = Math.sqrt(w * w + x * x + y * y + z * z) || 1;
  w /= n; x /= n; y /= n; z /= n;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

export function axisAngleMat(ax, ang) {
  const c = Math.cos(ang), s = Math.sin(ang), t = 1 - c;
  const x = ax[0], y = ax[1], z = ax[2];
  return [
    t * x * x + c, t * x * y - s * z, t * x * z + s * y,
    t * x * y + s * z, t * y * y + c, t * y * z - s * x,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c,
  ];
}

// Rotation matrix -> unit quaternion [w,x,y,z] (Shepperd's branch pick).
export function matToQuat(M) {
  const tr = M[0] + M[4] + M[8];
  let w, x, y, z;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s; x = (M[7] - M[5]) / s; y = (M[2] - M[6]) / s; z = (M[3] - M[1]) / s;
  } else if (M[0] > M[4] && M[0] > M[8]) {
    const s = Math.sqrt(1 + M[0] - M[4] - M[8]) * 2;
    w = (M[7] - M[5]) / s; x = 0.25 * s; y = (M[1] + M[3]) / s; z = (M[2] + M[6]) / s;
  } else if (M[4] > M[8]) {
    const s = Math.sqrt(1 + M[4] - M[0] - M[8]) * 2;
    w = (M[2] - M[6]) / s; x = (M[1] + M[3]) / s; y = 0.25 * s; z = (M[5] + M[7]) / s;
  } else {
    const s = Math.sqrt(1 + M[8] - M[0] - M[4]) * 2;
    w = (M[3] - M[1]) / s; x = (M[2] + M[6]) / s; y = (M[5] + M[7]) / s; z = 0.25 * s;
  }
  const n = Math.sqrt(w * w + x * x + y * y + z * z) || 1;
  return [w / n, x / n, y / n, z / n];
}

// Compose two poses, mju_mulPose convention: pose 1 applied after pose 2.
export function poseAfter(p1, q1, p2, q2) {
  const o = matVec(quatToMat(q1), p2);
  return { p: [p1[0] + o[0], p1[1] + o[1], p1[2] + o[2]], q: quatMul(q1, q2) };
}
export function quatMul(a, b) {
  const [aw, ax, ay, az] = a, [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

// Eigen-decomposition of a symmetric 3x3 (cyclic Jacobi). Returns values and
// column eigenvectors as a row-major matrix V (columns are the vectors).
export function eigSym3(Ain) {
  const A = Ain.slice();
  let V = IDENT.slice();
  for (let sweep = 0; sweep < 60; sweep++) {
    const off = Math.abs(A[1]) + Math.abs(A[2]) + Math.abs(A[5]);
    if (off < 1e-22) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      const apq = A[p * 3 + q];
      if (Math.abs(apq) < 1e-300) continue;
      const app = A[p * 3 + p], aqq = A[q * 3 + q];
      const theta = (aqq - app) / (2 * apq);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) {
        const akp = A[k * 3 + p], akq = A[k * 3 + q];
        A[k * 3 + p] = c * akp - s * akq;
        A[k * 3 + q] = s * akp + c * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = A[p * 3 + k], aqk = A[q * 3 + k];
        A[p * 3 + k] = c * apk - s * aqk;
        A[q * 3 + k] = s * apk + c * aqk;
      }
      for (let k = 0; k < 3; k++) {
        const vkp = V[k * 3 + p], vkq = V[k * 3 + q];
        V[k * 3 + p] = c * vkp - s * vkq;
        V[k * 3 + q] = s * vkp + c * vkq;
      }
    }
  }
  return { values: [A[0], A[4], A[8]], V };
}

// ---- body coordinates -> physical targets (the generator's formulas) ----
export function targets(c, laws) {
  const leg = Math.exp(c.log_leg), share = Math.exp(c.log_share);
  const law = (k) => Math.exp(laws[k].a + laws[k].b * Math.log(leg) + c['res_' + k]);
  const t = {
    leg, share,
    len_thigh: share * leg, len_shank: (1 - share) * leg,
    mass: law('mass'), torso: law('torso'), upper_arm: law('upper_arm'), foot: law('foot'),
    hip_w: Math.exp(c.log_hip_w), shoulder_w: Math.exp(c.log_shoulder_w),
    foot_w: Math.exp(c.log_foot_w), ankle_h: Math.exp(c.log_ankle_h),
    forearm: Math.exp(c.log_forearm),
    thick_thigh: Math.exp(c.log_thick_thigh), thick_shank: Math.exp(c.log_thick_shank),
    thick_upper_arm: Math.exp(c.log_thick_upper_arm), thick_forearm: Math.exp(c.log_thick_forearm),
  };
  const mgl = t.mass * GRAV * leg;
  t.torque_hip = Math.exp(laws.torque_hip.a + laws.torque_hip.b * Math.log(mgl) + c.res_torque_hip);
  t.torque_knee = Math.exp(laws.torque_knee.a + laws.torque_knee.b * Math.log(mgl) + c.res_torque_knee);
  for (const g of ['ankle', 'waist', 'shoulder', 'elbow', 'wrist'])
    t['torque_' + g] = Math.exp(c['log_torque_' + g]);
  const r = {};
  let sum = 0;
  for (const k of ['thigh', 'shank', 'foot', 'upper_arm', 'forearm_hand']) {
    r[k] = Math.exp(c['log_share_' + k]);
    sum += r[k];
  }
  const T = t.mass / (1 + 2 * sum);
  t.group_mass = {
    torso: T, thigh: r.thigh * T, shank: r.shank * T, foot: r.foot * T,
    upper_arm: r.upper_arm * T, forearm_hand: r.forearm_hand * T,
  };
  t.kp_x = Math.exp(c.family_kp);
  t.zeta_x = Math.exp(c.family_zeta);
  t.armature_x = Math.exp(c.family_armature);
  return t;
}

export function regionRatios(t, t0) {
  return {
    thigh: { l: t.len_thigh / t0.len_thigh, w: t.thick_thigh / t0.thick_thigh },
    shank: { l: t.len_shank / t0.len_shank, w: t.thick_shank / t0.thick_shank },
    upper_arm: { l: t.upper_arm / t0.upper_arm, w: t.thick_upper_arm / t0.thick_upper_arm },
    forearm: { l: t.forearm / t0.forearm, w: t.thick_forearm / t0.thick_forearm },
    foot: { x: t.foot / t0.foot, y: t.foot_w / t0.foot_w, z: t.ankle_h / t0.ankle_h },
    torso: { x: 1, y: t.shoulder_w / t0.shoulder_w, z: t.torso / t0.torso },
    pelvis: { x: 1, y: t.hip_w / t0.hip_w, z: 1 },
    mass: {
      pelvis: t.group_mass.torso / t0.group_mass.torso,
      torso: t.group_mass.torso / t0.group_mass.torso,
      thigh: t.group_mass.thigh / t0.group_mass.thigh,
      shank: t.group_mass.shank / t0.group_mass.shank,
      foot: t.group_mass.foot / t0.group_mass.foot,
      upper_arm: t.group_mass.upper_arm / t0.group_mass.upper_arm,
      forearm: t.group_mass.forearm_hand / t0.group_mass.forearm_hand,
    },
  };
}

// Per-body stretch matrices in each body's own frame, for the preview only.
export function bodyScales(model, rr) {
  const out = [], bodies = model.bodies;
  for (let i = 0; i < bodies.length; i++) {
    const b = bodies[i], r = b.region;
    let S;
    if (r === 'thigh' || r === 'shank' || r === 'upper_arm' || r === 'forearm') {
      const l = rr[r].l, w = rr[r].w;
      let d = null;
      if (b.main_child >= 0) {
        const p = bodies[b.main_child].pos;
        const n = Math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        if (n > 0.03) d = [p[0] / n, p[1] / n, p[2] / n];
      }
      if (d) {
        S = [
          w + (l - w) * d[0] * d[0], (l - w) * d[0] * d[1], (l - w) * d[0] * d[2],
          (l - w) * d[1] * d[0], w + (l - w) * d[1] * d[1], (l - w) * d[1] * d[2],
          (l - w) * d[2] * d[0], (l - w) * d[2] * d[1], w + (l - w) * d[2] * d[2],
        ];
      } else {
        const u = b.main_child >= 0 ? w : Math.sqrt(l * w);
        S = [u, 0, 0, 0, u, 0, 0, 0, u];
      }
    } else {
      const D = rr[r] || { x: 1, y: 1, z: 1 };
      const R = b.R0, dd = [D.x, D.y, D.z];
      S = [0, 0, 0, 0, 0, 0, 0, 0, 0];
      for (let a = 0; a < 3; a++)
        for (let c2 = 0; c2 < 3; c2++) {
          let s = 0;
          for (let k = 0; k < 3; k++) s += R[k * 3 + a] * dd[k] * R[k * 3 + c2];
          S[a * 3 + c2] = s;
        }
    }
    out.push(S);
  }
  return out;
}

// Forward kinematics of the exported preview model. scales: bodyScales or null.
export function fk(model, qpos, scales) {
  const bodies = model.bodies, P = [], R = [];
  for (let i = 0; i < bodies.length; i++) {
    const b = bodies[i];
    let p, r;
    if (b.parent < 0) {
      p = b.pos.slice();
      r = quatToMat(b.quat);
    } else {
      const off = scales ? matVec(scales[b.parent], b.pos) : b.pos;
      const o = matVec(R[b.parent], off);
      p = [P[b.parent][0] + o[0], P[b.parent][1] + o[1], P[b.parent][2] + o[2]];
      r = matMul(R[b.parent], quatToMat(b.quat));
    }
    for (const jt of b.joints) {
      if (jt.type === 'free') {
        p = [qpos[jt.qadr], qpos[jt.qadr + 1], qpos[jt.qadr + 2]];
        r = quatToMat([qpos[jt.qadr + 3], qpos[jt.qadr + 4], qpos[jt.qadr + 5], qpos[jt.qadr + 6]]);
      } else {
        const rj = axisAngleMat(jt.axis, qpos[jt.qadr] - jt.q0);
        const an = scales ? matVec(scales[i], jt.pos) : jt.pos;
        const ra = matVec(rj, an);
        const sh = matVec(r, [an[0] - ra[0], an[1] - ra[1], an[2] - ra[2]]);
        p = [p[0] + sh[0], p[1] + sh[1], p[2] + sh[2]];
        r = matMul(r, rj);
      }
    }
    P.push(p);
    R.push(r);
  }
  return { P, R };
}

export function frameQpos(clip, nq, qScale, f, out) {
  out = out || new Array(nq);
  const w = nq - 3;
  out[0] = clip.rootArr[f * 3];
  out[1] = clip.rootArr[f * 3 + 1];
  out[2] = clip.rootArr[f * 3 + 2];
  for (let k = 0; k < w; k++) out[3 + k] = clip.restArr[f * w + k] / qScale;
  return out;
}

export function floorShift(model, pose, rr) {
  let low = Infinity;
  const ids = [model.key.left.ankle, model.key.right.ankle];
  for (let i = 0; i < 2; i++) {
    const z = pose.P[ids[i]][2] - model.sole_drop[String(ids[i])] * rr.foot.z;
    if (z < low) low = z;
  }
  return -low;
}
