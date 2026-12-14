// Motion export: download the selected motion (or every motion of the robot)
// on the current body as JSON or CSV. Each frame carries time, root position
// and every joint angle; metadata names the robot, motion, fps, source and the
// body slider values. Recorded clips come straight from the stored rollout;
// live-only or edited bodies come from the reference the simulator tracks.

import { frameQpos } from './kinematics.js';
import { t as tr, motionLabel } from './i18n.js';

const J = 29;
const r6 = (x) => Math.round(x * 1e6) / 1e6;

// Hinge joint names in qpos order (the free root occupies qadr 0..6).
export function jointNames(model) {
  const js = [];
  for (const b of model.bodies)
    for (const jt of b.joints)
      if (jt.type !== 'free' && jt.qadr >= 7) js.push(jt);
  js.sort((a, b) => a.qadr - b.qadr);
  return js.map((j) => j.name);
}

// Frames of a stored recording: [time, root_x, root_y, root_z, ...joint angles].
export function recordedFrames(clip, model, qScale, fps) {
  const nq = model.nq, rows = [];
  for (let f = 0; f < clip.n; f++) {
    const q = frameQpos(clip, nq, qScale, f);
    const row = [r6(f / fps), r6(q[0]), r6(q[1]), r6(q[2])];
    for (let k = 7; k < nq; k++) row.push(r6(q[k]));
    rows.push(row);
  }
  return rows;
}

// Frames of the reference the live engine tracks on this body. The root comes
// from the reference position; joint angles are the robot's default pose with
// the policy-space slots overridden by the reference (mapped through tr).
export function referenceFrames(eng, c, fps) {
  fps = fps || 50;
  const b = eng.body, tr = b.tr, n = c.frames, rows = [];
  for (let f = 0; f < n; f++) {
    const rf = Math.min(f, c.refFrames - 1);
    const joints = b.q0n.slice();
    for (let s = 0; s < J; s++)
      if (tr.mask[s]) joints[tr.index[s]] = c.q[J * rf + s] * tr.sign[s] + tr.offset[s];
    const row = [r6(f / fps), r6(c.p[3 * rf]), r6(c.p[3 * rf + 1]), r6(c.p[3 * rf + 2])];
    for (let k = 0; k < joints.length; k++) row.push(r6(joints[k]));
    rows.push(row);
  }
  return rows;
}

function sourceOf(c) {
  if (c.carried) return 'reference carried from ' + c.carried.from;
  if (c.ik) return 'reference retargeted to this body';
  return 'reference motion';
}

// Build the export payload. which: 'one' (selected motion) or 'all'.
// ctx supplies the page state and the lazy engine/clip accessors.
export async function buildExport(ctx, which, onProgress) {
  const S = ctx.S;
  const list = which === 'one' ? [ctx.motionOf(S.motion)] : ctx.motionsHere();
  const names = jointNames(S.model);
  const body = {};
  const coords = ctx.bodyCoords();
  for (const s of S.cfg.sliders) body[s.id] = r6(coords[s.id]);
  const motions = [];
  let eng = null;
  for (let k = 0; k < list.length; k++) {
    const m = list[k];
    if (!m) continue;
    if (onProgress) onProgress(k + 1, list.length, motionLabel(m));
    const rec = ctx.recOf(m.id);
    let frames, fps, source;
    if (ctx.isReal() && rec) {
      frames = recordedFrames(rec, S.model, S.roll.q_scale, S.roll.fps);
      fps = S.roll.fps;
      source = 'recorded simulation';
    } else {
      if (!eng) eng = await ctx.engine();
      const c = await ctx.clip(eng, m);
      if (!c) continue;
      frames = referenceFrames(eng, c, 50);
      fps = 50;
      source = sourceOf(c);
    }
    motions.push({ motion_id: m.id, motion_label: m.label, fps, source, frames });
    // Yield so the progress line paints and the tab stays responsive.
    await new Promise((r) => setTimeout(r, 0));
  }
  if (which === 'one') {
    const m = motions[0];
    if (!m) return null;
    return { robot: S.base, motion_id: m.motion_id, motion_label: m.motion_label,
             fps: m.fps, source: m.source, body, joint_names: names, frames: m.frames };
  }
  return { robot: S.base, body, joint_names: names, motions };
}

function csvField(v) {
  const s = String(v);
  return /[",\n]/.test(s) ? '"' + s.replace(/"/g, '""') + '"' : s;
}

export function toJSON(payload) {
  return JSON.stringify(payload, null, 1);
}

export function toCSV(payload, which) {
  const lines = [];
  const meta = (k, v) => lines.push('# ' + k + '=' + v);
  meta('robot', payload.robot);
  if (which === 'one') {
    meta('motion_id', payload.motion_id);
    meta('motion_label', payload.motion_label);
    meta('fps', payload.fps);
    meta('source', payload.source);
  }
  for (const k of Object.keys(payload.body)) meta('body.' + k, payload.body[k]);
  const names = payload.joint_names;
  if (which === 'one') {
    lines.push(['time', 'root_x', 'root_y', 'root_z'].concat(names).map(csvField).join(','));
    for (const row of payload.frames) lines.push(row.map(csvField).join(','));
  } else {
    lines.push(['motion_id', 'motion_label', 'fps', 'source', 'time', 'root_x', 'root_y', 'root_z']
      .concat(names).map(csvField).join(','));
    for (const m of payload.motions)
      for (const row of m.frames)
        lines.push([m.motion_id, m.motion_label, m.fps, m.source].concat(row).map(csvField).join(','));
  }
  return lines.join('\n') + '\n';
}

export function download(name, text, mime) {
  const blob = new Blob([text], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

// Wire the dock's Export button and its popover.
export function wireExportUI(ctx) {
  const btn = document.getElementById('exportBtn');
  const pop = document.getElementById('exportPop');
  const note = document.getElementById('exportNote');
  if (!btn || !pop) return;
  const setBusy = (on) => {
    pop.querySelectorAll('button[data-export]').forEach((b) => { b.disabled = on; });
  };
  btn.addEventListener('click', () => {
    const open = pop.hidden;
    pop.hidden = !open;
    btn.setAttribute('aria-expanded', open ? 'true' : 'false');
    if (open) note.textContent = '';
  });
  document.addEventListener('pointerdown', (e) => {
    if (!pop.hidden && !pop.contains(e.target) && !btn.contains(e.target)) {
      pop.hidden = true; btn.setAttribute('aria-expanded', 'false');
    }
  });
  pop.addEventListener('click', async (e) => {
    const b = e.target.closest && e.target.closest('[data-export]');
    if (!b || b.disabled) return;
    const [which, fmt] = b.getAttribute('data-export').split(':');
    setBusy(true);
    note.textContent = tr('export.preparing', 'Preparing export…');
    try {
      const payload = await buildExport(ctx, which, (k, n, label) => {
        note.textContent = tr('export.progress', 'Exporting {k} / {n} · {label}…', { k, n, label });
      });
      if (!payload) { note.textContent = tr('export.nothing', 'Nothing to export.'); setBusy(false); return; }
      const robot = ctx.S.base;
      const stem = which === 'one'
        ? 'byor_' + robot + '_' + ctx.S.motion
        : 'byor_' + robot + '_all_motions';
      if (fmt === 'json') download(stem + '.json', toJSON(payload), 'application/json');
      else download(stem + '.csv', toCSV(payload, which), 'text/csv');
      note.textContent = tr('export.done', 'Downloaded {name}', { name: stem + '.' + fmt });
    } catch (err) {
      note.textContent = tr('export.failed', 'Export failed: {err}', { err: (err && err.message) || err });
    }
    setBusy(false);
  });
}
