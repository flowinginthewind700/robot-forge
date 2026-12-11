// Node validation of the body math against MuJoCo and the stored tensors.
// Run: npm test  (from app/)
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import loadMujoco from '../public/data/mujoco.js';
import { asF32, quatToMat, matMul, transpose } from '../src/modules/kinematics.js';
import * as BM from '../src/modules/bodymodel.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const dataDir = path.join(here, '..', 'public', 'data');
const readJSON = (f) => JSON.parse(readFileSync(path.join(dataDir, f), 'utf8'));

let failures = 0;
function check(name, cond, detail) {
  if (cond) console.log('ok   ' + name);
  else { failures++; console.log('FAIL ' + name + (detail ? ' :: ' + detail : '')); }
}
function maxDiff(a, b) {
  let m = 0;
  for (let i = 0; i < Math.min(a.length, b.length); i++) m = Math.max(m, Math.abs(a[i] - b[i]));
  return m;
}

const mj = await loadMujoco({ wasmBinary: readFileSync(path.join(dataDir, 'mujoco.wasm')) });
const B = readJSON('live_g1.json');
const model = mj.MjModel.from_xml_string(B.xml);
const data = new mj.MjData(model);

const nat = B.qadr.map((a) => {
  for (let j = 0; j < model.njnt; j++) if (model.jnt_qposadr[j] === a) return j;
  throw new Error('joint address');
});
const E = B.edit, G = B.geom;
const slotNames = [];
for (const s of E.slots) slotNames[s.slot] = s.name;
const motors = {};
for (const sl of E.slots) motors[sl.slot] = { tau: sl.tau, kp: sl.kp, kd: sl.kd, damp: sl.damp, arm: sl.arm };
const desc0 = asF32(B.policy.desc);
const DP = { nat, tr: B.tr, q0n: B.q0n, root: G.root, pelvis: G.pelvis, slotNames, baseDesc: desc0, const: { REF_LEG: 0.7, ...E.const } };

// 1. bodyDesc reproduces the stored description. Column 26 (reach/L) was
// exported from Python with slightly different geom bounds; the live engine
// recomputes it in JS exactly as here, so a loose bound on that column only.
const De = BM.bodyDesc(mj, model, data, { ...DP, motors });
let dOther = 0, dReach = 0;
for (let s = 0; s < 29; s++)
  for (let c = 0; c < 27; c++) {
    const d = Math.abs(De.desc[27 * s + c] - desc0[27 * s + c]);
    if (c === 26) dReach = Math.max(dReach, d);
    else dOther = Math.max(dOther, d);
  }
check('bodyDesc vs stored desc (cols 0-25)', dOther < 1e-4, 'maxDiff ' + dOther);
check('bodyDesc reach col within exporter tolerance', dReach < 0.09, 'maxDiff ' + dReach);
check('bodyDesc L vs edit.L', Math.abs(De.L - E.L) < 1e-6, De.L + ' vs ' + E.L);
check('bodyDesc M vs edit.M', Math.abs(De.M - E.M) < 1e-6, De.M + ' vs ' + E.M);

// 2. kinTables reproduces the stored frontend tables.
const KP = { tracked: G.tracked, nat, tr: B.tr, q0n: B.q0n, depth: B.frontend.depth };
const T = BM.kinTables(model, KP);
const fe = B.frontend;
check('kinTables k_cols', T.k_cols.every((v, i) => Number(v) === fe.k_cols[i]));
for (const k of ['k_sign', 'k_offset', 'k_pos', 'k_rot', 'k_axis', 'k_fpos', 'k_frot']) {
  const d = maxDiff(T[k], asF32(fe[k]));
  check('kinTables ' + k, d < 2e-6, 'maxDiff ' + d);
}
const dOff = BM.hipOffset(T, asF32(fe.C));
check('hipOffset vs stored d', maxDiff(dOff, asF32(fe.d)) < 2e-6, 'maxDiff ' + maxDiff(dOff, asF32(fe.d)));

// 3. fkRole matches MuJoCo kinematics at random poses.
let worst = 0;
const rng = (() => { let s = 42; return () => (s = (s * 1664525 + 1013904223) >>> 0) / 4294967296; })();
for (let trial = 0; trial < 30; trial++) {
  const qpos = data.qpos;
  qpos.set(model.qpos0);
  const p = [rng() * 2 - 1, rng() * 2 - 1, 0.5 + rng()];
  const qq = [rng() * 2 - 1, rng() * 2 - 1, rng() * 2 - 1, rng() * 2 - 1];
  const qn = Math.hypot(...qq);
  const quat = qq.map((x) => x / qn);
  qpos.set(p, 0);
  qpos.set(quat, 3);
  const qc = new Float32Array(29);
  for (let i = 0; i < nat.length; i++) qpos[model.jnt_qposadr[nat[i]]] = B.q0n[i];
  for (let s = 0; s < 29; s++) {
    if (B.tr.mask[s]) {
      qc[s] = (rng() * 2 - 1) * 0.6;
      qpos[model.jnt_qposadr[nat[B.tr.index[s]]]] = qc[s] * B.tr.sign[s] + B.tr.offset[s];
    }
  }
  mj.mj_kinematics(model, data);
  const R = quatToMat(quat);
  G.tracked.forEach((tb, role) => {
    const got = BM.fkRole(T, role, p, R, qc);
    for (let k = 0; k < 3; k++) worst = Math.max(worst, Math.abs(got.p[k] - data.xpos[3 * tb + k]));
    for (let k = 0; k < 9; k++) worst = Math.max(worst, Math.abs(got.R[k] - data.xmat[9 * tb + k]));
  });
}
check('fkRole vs mj_kinematics (30 random poses)', worst < 2e-5, 'worst ' + worst);

// 4. Identity ratios rebuild the same model. The inertia diagonal is
// re-eigendecomposed, so compare the full tensor in the body frame, not the
// diagonal entries (their order may rotate with the eigenbasis).
const q1 = BM.identityRatios();
const xml1 = BM.fillTemplate(G.template, BM.bodyValues(G, q1));
const m1 = mj.MjModel.from_xml_string(xml1);
const tensor = (m, b) => {
  const R = quatToMat(Array.from(m.body_quat.subarray(4 * b, 4 * b + 4)));
  const qi = Array.from(m.body_iquat.subarray(4 * b, 4 * b + 4));
  const Ri = matMul(R, quatToMat(qi));
  const I = m.body_inertia;
  const D = [I[3 * b], 0, 0, 0, I[3 * b + 1], 0, 0, 0, I[3 * b + 2]];
  return matMul(matMul(Ri, D), transpose(Ri));
};
let wp = 0, wi = 0, wm = 0, wip = 0;
for (let b = 0; b < model.nbody; b++) {
  for (let k = 0; k < 3; k++) {
    wp = Math.max(wp, Math.abs(m1.body_pos[3 * b + k] - model.body_pos[3 * b + k]));
    wip = Math.max(wip, Math.abs(m1.body_ipos[3 * b + k] - model.body_ipos[3 * b + k]));
  }
  wm = Math.max(wm, Math.abs(m1.body_mass[b] - model.body_mass[b]));
  const A = tensor(m1, b), Bt = tensor(model, b);
  for (let k = 0; k < 9; k++) wi = Math.max(wi, Math.abs(A[k] - Bt[k]));
}
check('identity rebuild body_pos', wp < 1e-9, 'worst ' + wp);
check('identity rebuild ipos', wip < 1e-9, 'worst ' + wip);
check('identity rebuild inertia tensor', wi < 1e-9, 'worst ' + wi);
check('identity rebuild mass', wm < 1e-9, 'worst ' + wm);

// 5. A stretched body compiles and its description stays finite.
const q2 = BM.identityRatios();
q2.len.thigh = 1.3; q2.len.shank = 1.2; q2.thick.thigh = 1.4; q2.hip_w = 1.5; q2.foot.z = 1.2;
const m2 = mj.MjModel.from_xml_string(BM.fillTemplate(G.template, BM.bodyValues(G, q2)));
const d2 = new mj.MjData(m2);
const motors2 = {};
for (const sl of E.slots) motors2[sl.slot] = { tau: sl.tau, kp: sl.kp, kd: sl.kd, damp: sl.damp, arm: sl.arm };
const De2 = BM.bodyDesc(mj, m2, d2, { ...DP, motors: motors2 });
check('stretched body desc finite', De2.desc.every((x) => Number.isFinite(x)));
check('stretched body longer legs', De2.L > De.L, De2.L + ' vs ' + De.L);
const T2 = BM.kinTables(m2, KP);
check('stretched kinTables finite', [...T2.k_pos, ...T2.k_rot].every((x) => Number.isFinite(x)));

console.log(failures ? failures + ' FAILURES' : 'all body checks passed');
process.exit(failures ? 1 : 0);
