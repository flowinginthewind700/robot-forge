// Shell warp for a body with changed proportions: one space warp for the
// whole robot in its standing pose, so overlapping shells of neighbouring
// links agree (no steps or gaps at the joints).
//
// A bone runs from a link's joint to a child link's joint. Near a joint every
// bone touching it reports the same displacement (rigid zones at both ends,
// ramp between), so the shell keeps its shape there. Points blend the bones'
// displacements with inverse-square-distance weights. A thickness term
// stretches points away from the bone axis on limb bones.
//
// Which bones a link listens to: trunk links to nearby trunk bones only; limb
// links to their own limb's bones plus nearby trunk bones. Leaf links and
// small parts are handled by the caller (rigid move).

const R0 = 0.045, MIN_STRETCH = 0.35, EDGE = 0.15, EPS = 0.01, TREE = 4;
export const SMALL = 0.08;

// Rigid-zone ramp: 0 near the start, 1 near the end, smooth between.
export function ramp(t) {
  const e = EDGE, k = 1 / (1 - e);
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  if (t < e) return 0.5 * k * t * t / e;
  if (t > 1 - e) return 1 - 0.5 * k * (1 - t) * (1 - t) / e;
  return k * (t - 0.5 * e);
}

// parents: link parent ids (-1 for root); jointed: link has its own joint
// (welded links count as their parent). Parents must come before children.
export function structure(parents, jointed) {
  const n = parents.length;
  const owner = new Array(n), sk = new Array(n), trunk = new Array(n), limb = new Array(n), leaf = new Array(n);
  const own = [], kids = {}, size = {};
  for (let i = 0; i < n; i++) owner[i] = (!jointed[i] && parents[i] >= 0) ? owner[parents[i]] : i;
  for (let i = 0; i < n; i++) { sk[i] = -1; trunk[i] = false; limb[i] = -1; leaf[i] = false; }
  for (let i = 0; i < n; i++) if (owner[i] === i) {
    sk[i] = parents[i] >= 0 ? owner[parents[i]] : -1;
    own.push(i); kids[i] = []; size[i] = 1;
  }
  for (const c of own) if (sk[c] >= 0) kids[sk[c]].push(c);
  for (let k = own.length - 1; k >= 0; k--) {
    const i = own[k];
    if (sk[i] >= 0) size[sk[i]] += size[i];
  }
  for (const c of own) {
    let big = 0;
    for (const x of kids[c]) if (size[x] >= 3) big++;
    if (sk[c] < 0 || big >= 2) {
      for (let x = c; x >= 0; x = sk[x]) trunk[x] = true;
    }
  }
  for (const c of own) if (!trunk[c]) limb[c] = trunk[sk[c]] ? c : limb[sk[c]];
  for (const c of own) leaf[c] = !trunk[c] && kids[c].length === 0;
  // Tree distances between jointed links (children and skeleton parent).
  const adj = {}, tdist = {};
  for (const c of own) {
    adj[c] = kids[c].slice();
    if (sk[c] >= 0) adj[c].push(sk[c]);
  }
  for (const s of own) {
    const d = { [s]: 0 }, queue = [s];
    while (queue.length) {
      const u = queue.shift();
      for (const v of adj[u]) if (d[v] === undefined) { d[v] = d[u] + 1; queue.push(v); }
    }
    tdist[s] = d;
  }
  return { owner, sk, trunk, limb, leaf, tdist, own };
}

// P: joint place per link on the base body; D: how far each joint moves;
// sigma: per-link thickness factor (1 on the trunk). One bone per jointed
// link, from its skeleton parent.
export function makeBones(st, P, D, sigma) {
  const bones = { p: [], c: [], A: [], u: [], L: [], r: [], Dp: [], Dd: [], sg: [], clamped: 0 };
  for (const c of st.own) {
    const p = st.sk[c] < 0 ? c : st.sk[c];
    const A = P[p], Bp = P[c];
    const dx = Bp[0] - A[0], dy = Bp[1] - A[1], dz = Bp[2] - A[2];
    const L = Math.sqrt(dx * dx + dy * dy + dz * dz);
    const u = L > 1e-6 ? [dx / L, dy / L, dz / L] : [0, 0, 0];
    const Dd = [D[c][0] - D[p][0], D[c][1] - D[p][1], D[c][2] - D[p][2]];
    const Lg = L + Dd[0] * u[0] + Dd[1] * u[1] + Dd[2] * u[2];
    let r = Math.min(R0, 0.3 * L);
    if (Lg < L) {
      const rmax = (Lg - MIN_STRETCH * L) / (2 * (1 - MIN_STRETCH));
      if (rmax < r) { bones.clamped++; r = Math.max(0, rmax); }
    }
    bones.p.push(p); bones.c.push(c); bones.A.push(A); bones.u.push(u);
    bones.L.push(L); bones.r.push(r); bones.Dp.push(D[p]); bones.Dd.push(Dd);
    bones.sg.push(sigma && !st.trunk[p] && L > 1e-6 ? sigma[p] : 1);
  }
  return bones;
}

// Bone indices a link listens to.
export function boneSet(link, bones, st) {
  const o = st.owner[link], td = st.tdist[o], out = [];
  for (let i = 0; i < bones.p.length; i++) {
    const p = bones.p[i], c = bones.c[i];
    const near = td[p] !== undefined && td[c] !== undefined && td[p] <= TREE && td[c] <= TREE;
    const use = st.trunk[o]
      ? (st.trunk[p] && near)
      : ((st.limb[p] === st.limb[o] && !st.trunk[p]) || (st.trunk[p] && near));
    if (use) out.push(i);
  }
  return out;
}

// points: flat xyz buffer in the base standing pose; idx: bone indices.
// Returns the warped places, same length.
export function warp(points, idx, bones) {
  const n = points.length / 3, out = new Float64Array(points.length), nb = idx.length;
  const A = [], U = [], L = [], Rr = [], Dp = [], Dd = [], Sg = [];
  for (let k = 0; k < nb; k++) {
    const j = idx[k];
    A.push(bones.A[j]); U.push(bones.u[j]); L.push(bones.L[j]); Rr.push(bones.r[j]);
    Dp.push(bones.Dp[j]); Dd.push(bones.Dd[j]); Sg.push(bones.sg[j] - 1);
  }
  for (let i = 0; i < n; i++) {
    const px = points[3 * i], py = points[3 * i + 1], pz = points[3 * i + 2];
    let sw = 0, ox = 0, oy = 0, oz = 0;
    for (let k = 0; k < nb; k++) {
      const a = A[k], u = U[k];
      const rx = px - a[0], ry = py - a[1], rz = pz - a[2];
      const along = rx * u[0] + ry * u[1] + rz * u[2];
      const l = L[k], ac = along < 0 ? 0 : along > l ? l : along;
      const ex = rx - ac * u[0], ey = ry - ac * u[1], ez = rz - ac * u[2];
      const d2 = ex * ex + ey * ey + ez * ez + EPS * EPS, w = 1 / (d2 * d2);
      const s = l > 1e-6 ? ramp((ac - Rr[k]) / Math.max(l - 2 * Rr[k], 1e-9)) : 1;
      const g = Sg[k];
      ox += w * (Dp[k][0] + s * Dd[k][0] + g * (rx - along * u[0]));
      oy += w * (Dp[k][1] + s * Dd[k][1] + g * (ry - along * u[1]));
      oz += w * (Dp[k][2] + s * Dd[k][2] + g * (rz - along * u[2]));
      sw += w;
    }
    if (sw > 0) { ox /= sw; oy /= sw; oz /= sw; }
    out[3 * i] = px + ox; out[3 * i + 1] = py + oy; out[3 * i + 2] = pz + oz;
  }
  return out;
}
