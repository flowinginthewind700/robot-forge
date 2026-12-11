// Headless end-to-end check of the live engine: real MuJoCo WASM + real ONNX
// graphs, identity body, edited body, and robot-to-robot carry.
// Run: node scripts/test-engine.mjs  (from app/)
import { readFileSync } from 'node:fs';
import { fileURLToPath, pathToFileURL } from 'node:url';
import path from 'node:path';
import loadMujoco from '../public/data/mujoco.js';
import * as ort from '../public/data/ort.wasm.min.js';
import { LiveEngine, ratios } from '../src/modules/engine.js';
import { targets } from '../src/modules/kinematics.js';
import { asF32 } from '../src/modules/kinematics.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const dataDir = path.join(here, '..', 'public', 'data');
const readJSON = (f) => JSON.parse(readFileSync(path.join(dataDir, f), 'utf8'));

let failures = 0;
function check(name, cond, detail) {
  if (cond) console.log('ok   ' + name);
  else { failures++; console.log('FAIL ' + name + (detail ? ' :: ' + detail : '')); }
}
const finite = (a) => a.every(Number.isFinite);

const mj = await loadMujoco({ wasmBinary: readFileSync(path.join(dataDir, 'mujoco.wasm')) });
ort.env.wasm.numThreads = 1;
ort.env.wasm.wasmBinary = readFileSync(path.join(dataDir, 'ort-wasm.wasm'));
ort.env.wasm.wasmPaths = { mjs: pathToFileURL(path.join(dataDir, 'ort-wasm-glue.js')).href };

const parts = [0, 1, 2].map((i) => readJSON(`policy_onnx_part${i}.json`).b64).join('');
const policyBytes = Buffer.from(parts, 'base64');
const policy = await ort.InferenceSession.create(policyBytes, { executionProviders: ['wasm'] });
console.log('policy inputs:', policy.inputNames.join(','));

const B = readJSON('live_g1.json');
const frontend = await ort.InferenceSession.create(Buffer.from(B.frontend_onnx_b64, 'base64'), { executionProviders: ['wasm'] });
console.log('frontend inputs:', frontend.inputNames.length, 'outputs:', frontend.outputNames.join(','));

const eng = new LiveEngine(mj, ort, B, policy, frontend);
check('60 clips loaded', eng.clips.length === 60, String(eng.clips.length));
check('reset pose finite', finite(eng.readPose()));

// Identity edit reproduces the stored description.
eng.setBody(null, null);
{
  const d0 = asF32(B.policy.desc), d1 = eng.staticPolicy.desc.data;
  let m = 0;
  for (let i = 0; i < d0.length; i++) m = Math.max(m, Math.abs(d0[i] - d1[i]));
  check('identity setEdit desc', m < 1e-3, 'maxDiff ' + m);
}

// Track the first clip on the real body for 15 control steps.
for (let i = 0; i < 15; i++) await eng.step();
check('15 steps ran', eng.f === 15 && eng.ms.n === 15);
check('pose finite after steps', finite(eng.readPose()));
check('no early failure on real body', eng.failed === -1, 'failed at ' + eng.failed + ' err ' + eng.err.join(','));
check('tracking error small', eng.err[0] < 0.1 && eng.err[1] < 0.3, eng.err.join(','));
console.log('     err', eng.err.map((x) => x.toFixed(4)).join(','), 'ms/step', ((eng.ms.frontend + eng.ms.policy + eng.ms.physics) / eng.ms.n).toFixed(1));

// Edited body: longer legs. Retargeting must run and produce finite refs.
const cfg = readJSON('config.json');
const laws = cfg.laws || cfg.body_laws || null;
const baseCoords = B.edit && cfg.bases ? null : null;
// Build ratios directly (no slider coords needed here).
const q = {
  len: { thigh: 1.3, shank: 1.3, upper_arm: 1, forearm_hand: 1 },
  thick: { thigh: 1, shank: 1, upper_arm: 1, forearm_hand: 1 },
  foot: { x: 1, y: 1, z: 1 }, torso: 1, hip_w: 1, shoulder_w: 1,
  mass: { torso: 1, thigh: 1, shank: 1, foot: 1, upper_arm: 1, forearm_hand: 1 },
};
const e = { torque: {}, kp: 1, zeta: 1, armature: 1 };
const t0 = Date.now();
eng.setBody(q, e);
console.log('     setBody+retarget took', Date.now() - t0, 'ms');
check('geomOn after setBody', eng.geomOn === true);
const c = eng.clips[eng.ci];
check('retarget ran', !!c.ik && !c.ikError, c.ikError || '');
check('retarget refs finite', finite(c.p) && finite(c.q) && finite(c.R));
check('retarget foot error small', c.ik && c.ik.worstFootError < 0.05, c.ik ? String(c.ik.worstFootError) : '');
for (let i = 0; i < 8; i++) await eng.step();
check('edited body steps finite', finite(eng.readPose()));
console.log('     edited err', eng.err.map((x) => x.toFixed(4)).join(','), 'failed', eng.failed);

// Back to the real body.
eng.setBody(null, null);
check('useBase restores', eng.geomOn === false && eng.clips[eng.ci].p === eng.clips[eng.ci].p0);

// Carry: elf3 lacks the ball motions; carry v01 from g1.
const B2 = readJSON('live_elf3.json');
const fe2 = await ort.InferenceSession.create(Buffer.from(B2.frontend_onnx_b64, 'base64'), { executionProviders: ['wasm'] });
const eng2 = new LiveEngine(mj, ort, B2, policy, fe2);
check('elf3 lacks v01', !eng2.clips.some((x) => x.clip === 'v01'));
const t1 = Date.now();
const added = eng2.carryFrom(B, ['v01']);
console.log('     carry took', Date.now() - t1, 'ms');
check('carry added v01', added.length === 1 && added[0] === 'v01');
const cc = eng2.clips.find((x) => x.clip === 'v01');
check('carried refs finite', finite(cc.p) && finite(cc.q));
// The original solver reports the same ~0.167 m worst foot error on this
// carry (verified against it directly); the bound here mirrors that.
check('carried foot error within original behaviour', cc.carried.worstFootError < 0.2, String(cc.carried.worstFootError));
const ci = eng2.clips.indexOf(cc);
eng2.setClip(ci);
for (let i = 0; i < 8; i++) await eng2.step();
check('carried motion steps finite', finite(eng2.readPose()));
console.log('     carried err', eng2.err.map((x) => x.toFixed(4)).join(','), 'failed', eng2.failed);

if (failures) { console.log(failures + ' engine checks FAILED'); process.exit(1); }
console.log('all engine checks passed');
process.exit(0);
