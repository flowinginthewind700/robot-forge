// Page orchestration: robot picker, body-part rail and sliders, motion dock,
// recorded playback, live MuJoCo + ONNX simulation, boot/loading sequence,
// stats HUD and motion export. All data and libraries are local files.

import * as Core from './modules/kinematics.js';
import { Stage } from './modules/scene.js';
import { LiveEngine, ratios } from './modules/engine.js';
import { wireExportUI } from './modules/export.js';
import { makeTour } from './modules/tour.js';
// tr (not t): several functions here use t for the body targets.
import { t as tr, getLang, setLang, onLang, applyStatic, motionLabel, motionTag, sliderLabel, catLabel, partLabel, partHint } from './modules/i18n.js';

const $ = (id) => document.getElementById(id);
const fmt = (x, d) => x.toFixed(d);
const token = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const reduce = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
// SOFT: the recording plays first while the simulator loads behind a small chip.
// ?load=veil keeps the full loading screen instead.
const SOFT = !(window.BYOR_LOAD === 'veil' || /[?&]load=veil/.test(location.search));
// SPLIT: an alternative viewer + two-tab editor layout, asked for by the host
// page (window.BYOR_LAYOUT) or by ?layout=split; ?layout=classic opts out.
const SPLIT = !/[?&]layout=classic/.test(location.search) && (window.BYOR_LAYOUT === 'split' || /[?&]layout=split/.test(location.search));

const S = {
  cfg: null, base: null, model: null, roll: null, coords: null, t0: null, motion: null,
  mode: 'preview', frame: 0, playing: false, speed: 1, showMass: false, cache: {},
  hold: 0, acc: 0, last: 0, loading: 0,
  live: { index: null, mods: null, engines: {}, engine: null, loading: false, busy: false,
          acc: 0, hold: 0, buf: [], alpha: 0, raw: {}, trace: null },
  smooth: !/[?&]smooth=0/.test(location.search),
  avoid: !/[?&]avoid=0/.test(location.search),
  heavy: /[?&]heavy=2/.test(location.search) ? 2 : /[?&]heavy=0/.test(location.search) ? 0 : 1,
  heavyHeld: 0, monitor: false, part: null, cat: null, catFor: null,
  rr: null, scales: null, skinReady: false, shapeKey: null, skinDirty: false, skinInfo: null,
  hlT: 0, hlLast: -1, rootScene: null, realRoot: 0, randRef: null, partOf: {},
  liveReady: null, softDone: false, wantLive: false, toastOnLive: false,
  loadPct: 0, readyLeft: undefined, autoMass: false, exportEng: null,
  tab: 'body', segMode: null
};

const cam = {
  az: 0.7, el: 0.18, dist: 4.2, zoom: 1, jump: false, fixed: 0, hold: false, drag: null, down: null,
  target: { x: 0, y: 0.75, z: 0, set(x, y, z) { this.x = x; this.y = y; this.z = z; } }
};

// Body parts: their sliders, the links they light up, and the camera framing.
const PARTS = [
  { id: 'legs', label: 'Legs', icon: 'M9 3v8l-1 9h3M15 3v8l1 9h-3', regions: ['thigh', 'shank'], fy: 0.55, dist: 3.7,
    sliders: ['log_leg', 'log_share', 'log_thick_thigh', 'log_thick_shank'], hint: 'Leg length also moves torso height, arm and foot length, total mass and the hip and knee torque limits: the body generator ties them.' },
  { id: 'torso', label: 'Hips and torso', icon: 'M6 5h12l-2 12H8zM9 17v3M15 17v3', regions: ['pelvis', 'torso'], fy: 1.0, dist: 3.7, group: 'geometry',
    sliders: ['log_hip_w', 'log_shoulder_w', 'res_torso'], hint: 'How far apart the legs and the arms are mounted, and how tall the torso is.' },
  { id: 'arms', label: 'Arms', icon: 'M6 4c4 0 5 3 5 6l-2 9M18 4c-4 0-5 3-5 6l2 9', regions: ['upper_arm', 'forearm'], fy: 1.0, dist: 3.9,
    sliders: ['res_upper_arm', 'log_forearm', 'log_thick_upper_arm', 'log_thick_forearm'], hint: 'The hand stretches with the forearm.' },
  { id: 'feet', label: 'Feet', icon: 'M8 4v9l-4 5v2h9v-4l-1-3V4', regions: ['foot'], fy: 0.3, dist: 2.9,
    sliders: ['res_foot', 'log_foot_w', 'log_ankle_h'], hint: 'The foot keeps the robot\'s own shape, scaled.' },
  { id: 'mass', label: 'Mass', icon: 'M8 8h8l3 12H5zM12 8a2.5 2.5 0 1 0 0-5 2.5 2.5 0 0 0 0 5', regions: [], group: 'mass',
    sliders: [], hint: 'A share moves mass between that part, the torso and the other parts at the same total. The balls show each link\'s mass.' },
  { id: 'strength', label: 'Strength', icon: 'M13 2L5 14h6l-1 8 8-12h-6z', regions: [], group: 'motor',
    sliders: [], hint: 'The largest torque each joint group can give. Total mass also moves the hip and knee limits.' },
  { id: 'tuning', label: 'Motor tuning', icon: 'M4 18a8 8 0 1 1 16 0M12 18l4-6', regions: [],
    sliders: ['family_kp', 'family_zeta', 'family_armature'], hint: 'Stiffness, damping and rotor inertia of all joints together.' }
];

// Every motion kind is offered here, including the jumps, floor work and ball
// play the live page keeps out of its dock.
const CATS = [
  ['dance', 'Dance', ['p01', 'p02', 'p03', 'p04', 'p05', 'p06', 'p07', 'p08', 'p09', 'm04', 'm05', 'm06', 'm07', 'm12', 'n06', 'n07', 'n08', 'n09', 'n10']],
  ['act', 'Act it out', ['p10', 'p11', 'p12', 'p13', 'p14']],
  ['run', 'Walk and run', ['p15', 'm11', 'n01', 'n02', 'n03', 'n04', 'n05']],
  ['warm', 'Warm-up', ['w01', 'w02', 'w03', 'w04', 'w05', 'w06', 'w07', 'w08']],
  ['gest', 'Gestures', ['g01', 'g02', 'g03', 'g04', 'g05', 'g06', 'g07', 'g08']],
  ['jump', 'Jump', ['m01', 'm02', 'm03', 'n11', 'n12', 'n13']],
  ['floor', 'Floor', ['m08', 'm09', 'n14', 'n15']],
  ['ball', 'Ball', ['m10', 'v01', 'v02']]
];

// Starting points: slider positions as a share of each slider's travel.
const PRESETS = {
  wide: { log_leg: 0.337, res_upper_arm: 1, log_forearm: 1, log_hip_w: 1 },
  long: { log_leg: 0.95, log_thick_thigh: 0.25, log_thick_shank: 0.25 },
  hulk: { log_shoulder_w: 1, log_hip_w: 0.6, res_torso: 0.75, log_thick_thigh: 1, log_thick_shank: 1, log_thick_upper_arm: 1, log_thick_forearm: 1 },
  stocky: { log_leg: 0.337, res_upper_arm: 0, log_forearm: 0, log_hip_w: 1, log_shoulder_w: 1, res_foot: 0.34, log_foot_w: 1, log_ankle_h: 1, log_thick_thigh: 1 }
};

// Correlations of the 30 body coordinates measured on the training bodies
// (lower triangle, row by row); the random draw uses 0.5 R + 0.5 I.
const GEN_CORR = { names: ["log_leg","log_share","res_mass","res_torso","res_upper_arm","res_foot","log_hip_w","log_shoulder_w","log_foot_w","log_ankle_h","log_forearm","log_thick_thigh","log_thick_shank","log_thick_upper_arm","log_thick_forearm","log_share_thigh","log_share_shank","log_share_foot","log_share_upper_arm","log_share_forearm_hand","res_torque_hip","res_torque_knee","log_torque_ankle","log_torque_waist","log_torque_shoulder","log_torque_elbow","log_torque_wrist","family_armature","family_kp","family_zeta"],
  tri: [-0.1444,0,-0.4224,0,-0.1662,0.6581,0,-0.1283,0.6248,0.7088,0,-0.4352,0.4141,0.3247,0.5298,0.4024,-0.3549,0.2218,0.2141,0.2549,0.4851,0.329,0.0188,0.237,0.4531,0.4465,0.5497,0.6266,0.0123,-0.3755,0.3957,0.0254,-0.0686,0.5923,0.2959,0.3943,0.2298,0.0187,0.0047,-0.2359,-0.1245,0.1097,0.095,0.13,0.4869,0.2961,-0.3001,0.2616,0.1243,0.0997,0.307,0.467,0.3175,0.2376,-0.1801,-0.3245,0.5449,0.0016,0.0858,0.2067,-0.1457,-0.4212,-0.2804,-0.3581,-0.1698,0.0269,0.0476,-0.0081,-0.3345,-0.2588,-0.1915,0.4589,0.0557,0.1885,0.2461,0.0667,0.2172,0.1145,-0.0346,0.4168,-0.0748,-0.0419,0.0987,-0.0736,-0.4592,-0.1194,-0.2245,-0.2392,0.1292,0.7747,0.3794,0.2988,0.3021,-0.1259,-0.0251,0.2111,0.265,0.0367,0.189,-0.1643,-0.1107,0.2313,0.5437,0.5471,0.6635,0.1058,0.6237,-0.3515,-0.2093,-0.0866,-0.655,-0.4873,-0.385,-0.7669,-0.0404,-0.2457,0.5022,-0.1112,0.4348,0.3344,0.2623,-0.0913,-0.4771,-0.6143,-0.2932,-0.1546,-0.0871,-0.2901,-0.161,0.4371,-0.0459,-0.21,0.1669,-0.2344,-0.0494,0.2525,-0.3034,0.4503,-0.2994,-0.5376,-0.5502,-0.4743,-0.4819,-0.3831,0.1269,0.5733,-0.3163,0.2546,-0.0238,0.1204,-0.1367,0.3482,0.245,-0.262,0.5685,-0.4285,-0.1531,-0.0107,-0.4612,-0.5717,-0.3282,-0.695,-0.0894,-0.2315,0.5396,0.1145,0.4146,0.1676,0.7932,0.3462,0.3181,0.2113,-0.2683,-0.3286,-0.3626,-0.5818,-0.3707,0.0956,-0.2264,-0.1408,-0.1947,0.1565,-0.3556,0.0189,-0.2034,0.0053,0.088,0.1289,0.0749,-0.172,-0.0117,-0.5263,0.037,0.1806,-0.2228,0.004,-0.0125,-0.0759,0.3237,0.1525,-0.1799,-0.3434,-0.0109,-0.2247,-0.4564,-0.4947,-0.1108,-0.0209,-0.3645,0.1439,-0.0563,-0.5163,0.1785,0.3889,0.2674,0.4389,0.0756,0.0184,0.1835,-0.0909,0.1107,0.116,0.2984,0.1726,0.0509,-0.4632,-0.1527,-0.3955,-0.1945,-0.2338,0.6802,0.5018,0.0672,-0.264,-0.4226,-0.3458,0.07,0.4551,0.139,0.2727,0.6382,0.0117,-0.2846,0.2327,-0.3671,0.0833,-0.0576,0.5145,0.2138,-0.2104,0.0477,-0.0858,-0.2249,0.4388,-0.3177,0.3533,0.5504,0.5841,0.294,0.2695,0.318,-0.1217,-0.0024,-0.2146,-0.1873,-0.0926,-0.1738,0.1896,-0.0672,-0.0296,-0.5865,-0.1684,-0.1344,0.1752,0.3316,0.0468,0.2791,-0.629,0.3799,-0.0463,-0.1065,0.3873,0.2001,0.2168,0.696,0.1803,0.1359,-0.7289,0.0925,-0.3439,-0.3178,-0.6146,-0.0091,-0.1974,-0.6732,0.1329,0.3178,0.0487,0.1261,0.1197,0.0527,-0.4745,0.0162,-0.1479,-0.2961,0.1536,0.1784,0.1764,0.3635,-0.2842,0.1166,-0.6081,0.1523,-0.2561,-0.124,-0.5095,-0.1692,-0.226,-0.5554,0.6197,0.2759,-0.0303,-0.1231,0.0309,0.6535,0.1431,-0.2329,-0.1205,-0.28,-0.0523,-0.0199,-0.202,-0.0547,-0.1636,-0.2262,-0.0595,-0.3228,0.1674,-0.0328,0.1443,0.137,0.3687,-0.1618,0.1277,0.4293,-0.2019,-0.2583,-0.1469,0.2478,0.3406,0.5792,-0.1969,0.319,-0.0419,-0.377,-0.0791,-0.1637,0.0317,-0.0011,0.0524,0.0445,-0.0558,-0.114,-0.4195,-0.1435,-0.2182,0.0645,-0.0655,0.2943,-0.1143,-0.0012,-0.5054,-0.7106,0.004,-0.5244,0.048,0.0422,-0.0365,0.4528,-0.0708,0.0839,-0.1188,-0.1765,-0.1511,0.0966,0.247,0.1914,0.028,0.0246,-0.6849,-0.2896,-0.3599,-0.3759,-0.1182,0.0808,-0.1382,-0.3134,0.131,-0.0875,-0.5021,0.1644,0.0264,0.6501,0.4118,0.3528,0.3911,0.2561,-0.1746,-0.3033,0.2066,0.0532,0.2491,0.3945,0.3662,-0.0781,0.1681,-0.0972,-0.2984,0.4097,-0.2187,0.1279,-0.0549,0.1101,-0.2644,0.0341,0.1676,0.3414,0.3464,0.2268,0.3991,-0.0776,0.0113,-0.0494,-0.4999,-0.2275] };

const partById = (id) => PARTS.find((p) => p.id === id) || PARTS[0];
const catOf = (id) => { const c = CATS.find((c) => c[2].includes(id)); return c ? c[0] : 'more'; };

function fail(msg) { const e = $('err'); e.hidden = false; e.textContent = msg; }
function getJSON(name) {
  return fetch(name).then((r) => { if (!r.ok) throw new Error(name + ': HTTP ' + r.status); return r.json(); });
}

const stage = new Stage($('stage'), S, token);
const tourCtx = { S, SOFT, SPLIT, reduce, recOf, softGo, readyTick, setTab: (t) => setTab(t) };
const { Tour, tourMaybe, wireTour, placeBanners } = makeTour(tourCtx);

/* ---------------- body state ---------------- */

function sliderRange(s) {
  const b = S.cfg.base_coords[S.base][s.id];
  return { lo: Math.min(s.lo, b), hi: Math.max(s.hi, b), base: b };
}

// The coordinates the body is built from. "Thick = heavy" turns extra limb
// thickness into extra mass (share sliders + total mass, held in range); with
// "same motors" the torque limits stay put instead of rising with the weight.
function bodyCoords() {
  S.heavyHeld = 0;
  if (!S.heavy) return S.coords;
  const c = Object.assign({}, S.coords), b = S.randRef || S.cfg.base_coords[S.base];
  const by = {}; S.cfg.sliders.forEach((x) => { by[x.id] = x; });
  const t = Core.targets(S.coords, S.cfg.laws);
  const hold = (id, v) => { const r = sliderRange(by[id]), u = Math.max(r.lo, Math.min(r.hi, v)); if (u !== v) S.heavyHeld++; return u; };
  const T = t.group_mass.torso;
  let sum = 0, moved = false;
  for (const [region, slider] of [['thigh', 'log_thick_thigh'], ['shank', 'log_thick_shank'], ['upper_arm', 'log_thick_upper_arm'], ['forearm_hand', 'log_thick_forearm']]) {
    const d = 2 * (S.coords[slider] - b[slider]);
    if (Math.abs(d) > 1e-9) { moved = true; c['log_share_' + region] = hold('log_share_' + region, S.coords['log_share_' + region] + d); }
  }
  if (!moved) return S.coords;
  for (const k of ['thigh', 'shank', 'foot', 'upper_arm', 'forearm_hand']) sum += Math.exp(c['log_share_' + k]);
  c.res_mass = hold('res_mass', S.coords.res_mass + Math.log(T * (1 + 2 * sum) / t.mass));
  if (S.heavy === 2) {
    const dm = c.res_mass - S.coords.res_mass;
    c.res_torque_hip = hold('res_torque_hip', S.coords.res_torque_hip - S.cfg.laws.torque_hip.b * dm);
    c.res_torque_knee = hold('res_torque_knee', S.coords.res_torque_knee - S.cfg.laws.torque_knee.b * dm);
  }
  return c;
}

function isReal() {
  const b = S.cfg.base_coords[S.base];
  return S.cfg.sliders.every((s) => Math.abs(S.coords[s.id] - b[s.id]) < 1e-9);
}

function readout(s, t) {
  const v = S.coords[s.id];
  switch (s.readout) {
    case 'leg_m': return [t.leg, fmt(t.leg, 3) + ' m'];
    case 'share': return [t.share, fmt(100 * t.share, 1) + ' %'];
    case 'torso_m': return [t.torso, fmt(t.torso, 3) + ' m'];
    case 'upper_arm_m': return [t.upper_arm, fmt(t.upper_arm, 3) + ' m'];
    case 'foot_m': return [t.foot, fmt(t.foot, 3) + ' m'];
    case 'exp_m': return [Math.exp(v), fmt(Math.exp(v), 3) + ' m'];
    case 'mass_kg': return [t.mass, fmt(t.mass, 1) + ' kg'];
    case 'exp_ratio': return [Math.exp(v), fmt(100 * Math.exp(v), 1) + tr('unit.ofTorso', ' % of torso')];
    case 'torque_hip_nm': return [t.torque_hip, fmt(t.torque_hip, 0) + ' N m'];
    case 'torque_knee_nm': return [t.torque_knee, fmt(t.torque_knee, 0) + ' N m'];
    case 'exp_nm': return [Math.exp(v), fmt(Math.exp(v), 0) + ' N m'];
    default: return [Math.exp(v), 'x ' + fmt(Math.exp(v - S.cfg.base_coords[S.base][s.id]), 2)];
  }
}

function readoutBase(s) {
  const keep = S.coords;
  S.coords = S.cfg.base_coords[S.base];
  const r = readout(s, S.t0)[0];
  S.coords = keep;
  return r;
}

function refreshBody() {
  const t = Core.targets(bodyCoords(), S.cfg.laws), t0 = S.t0, real = isReal();
  S.rr = Core.regionRatios(t, t0);
  S.scales = real ? null : Core.bodyScales(S.model, S.rr);
  const shapeKey = S.base + '|' + S.mode + '|' + S.cfg.sliders.filter((x) => x.group === 'geometry').map((x) => S.coords[x.id].toFixed(5)).join(',');
  if (shapeKey !== S.shapeKey) { S.shapeKey = shapeKey; stage.scheduleSkin(); }
  const tiles = [[tr('tile.leg', 'Leg length'), fmt(t.leg, 3) + ' m'], [tr('tile.mass', 'Total mass'), fmt(t.mass, 1) + ' kg'],
                 [tr('tile.hipTorque', 'Hip torque limit'), fmt(t.torque_hip, 0) + ' N m'], [tr('tile.kneeTorque', 'Knee torque limit'), fmt(t.torque_knee, 0) + ' N m']];
  $('tiles').title = tr('tiles.title', 'Hip torque limit / (weight x leg length): {a} on this body, {b} on the original robot',
    { a: fmt(t.torque_hip / (t.mass * 9.81 * t.leg), 2), b: fmt(t0.torque_hip / (t0.mass * 9.81 * t0.leg), 2) });
  $('tiles').innerHTML = tiles.map((x) => '<div class="tile"><b>' + x[1] + '</b><span>' + x[0] + '</span></div>').join('');
  const changed = {};
  S.cfg.sliders.forEach((s) => {
    const row = $('row_' + s.id), r = readout(s, t), r0 = readoutBase(s), pct = 100 * (r[0] / r0 - 1);
    const moved = Math.abs(S.coords[s.id] - S.cfg.base_coords[S.base][s.id]) > 1e-9;
    if (moved) changed[S.partOf[s.id]] = (changed[S.partOf[s.id]] || 0) + 1;
    row.className = 'row' + (Math.abs(pct) > 0.05 ? ' changed' : '');
    $('val_' + s.id).innerHTML = r[1] + '<i>' + (Math.abs(pct) < 0.05 ? tr('val.original', 'original') : (pct > 0 ? '+' : '') + fmt(pct, 0) + ' %') + '</i>';
  });
  PARTS.forEach((p) => {
    const n = changed[p.id] || 0, e = $('cnt_' + p.id);
    e.textContent = n ? tr('cnt.changed', '{n} changed', { n }) : tr('cnt.sliders', p.list.length + (p.list.length === 1 ? ' slider' : ' sliders'), { n: p.list.length });
    e.parentNode.parentNode.classList.toggle('moved', n > 0);
  });
  // Status pills: what body is shown, and what kind of picture it is.
  const row = (a) => '<div class="srow">' + a.join('') + '</div>';
  const r1 = [], r2 = [], r3 = [];
  r1.push('<span class="pill">' + S.base + '</span>');
  if (real) r1.push('<span class="pill">' + tr('pill.original', 'Original robot') + '</span>');
  else if (liveCan()) r1.push('<span class="pill good">' + tr('pill.yoursLive', 'Your body: runs live') + '</span>');
  else if (!hasLive()) r3.push('<span class="pill warn">' + tr('pill.noLive', 'Changed body: shape preview only, live simulation is not prepared for this robot') + '</span>');
  else r3.push('<span class="pill warn">' + tr('pill.geomPreview', 'Changed proportions: shape preview only on this robot') + '</span>');
  if (!real && !liveCan()) r1.push('<span class="pill">' + tr('pill.yours', 'Your body') + '</span>');
  if (S.mode === 'track') {
    const res = resOf(S.motion) || [0, 0];
    r2.push('<span class="pill rec">' + tr('pill.rec', 'Recorded simulation, 50 Hz') + '</span>');
    r2.push('<span class="pill ' + (res[0] ? 'good' : 'bad') + '">' + tr('pill.tracking', 'Tracking: {v}', { v: res[0] ? tr('pass', 'pass') : tr('fail', 'fail') }) + '</span>');
  } else if (S.mode === 'live' && !S.live.editing) {
    r2.push('<span class="pill sim" id="livePill">' + tr('pill.live', 'Live: simulated in this tab') + '</span>');
    r3.push('<span class="pill" id="liveHud">' + tr('pill.starting', 'starting') + '</span>');
  } else {
    r2.push('<span class="pill pre">' + (S.mode === 'live' ? tr('pill.previewLetGo', 'Shape preview: let go to simulate') : tr('pill.previewOnly', 'Shape preview: not simulated')) + '</span>');
  }
  const st = [row(r1), row(r2)];
  if (r3.length) st.push(row(r3));
  $('status').innerHTML = st.join('');
  if (SPLIT && S.segMode !== S.mode) { // the two mode buttons show which picture this is
    S.segMode = S.mode;
    $('liveBtn').setAttribute('aria-pressed', S.mode === 'live' ? 'true' : 'false');
    $('trackBtn').setAttribute('aria-pressed', S.mode === 'track' ? 'true' : 'false');
  }
  liveBadge();
}

function motionsHere() {
  return S.cfg.motions.filter((m) => !m.bases || m.bases.includes(S.base) || (m.carry && geomLive()));
}
function motionOf(id) { return S.cfg.motions.find((m) => m.id === id) || null; }
function resOf(id) { const r = S.cfg.results[S.base]; return (r && r[id]) || null; }
function recOf(id) { return (S.roll && S.roll.clips[id]) || null; }

/* ---------------- drawing ---------------- */

function drawPreview() {
  if (stage.ghost) stage.ghost.visible = false;
  $('trace').hidden = true;
  const q = S.model.q_stand.slice();
  q[0] = 0; q[1] = 0;
  // Face the way the chosen motion starts, so nothing turns when it begins.
  const Y = S.cfg.start_yaw_deg || {};
  let yaw = (Y[S.base] || {})[S.motion];
  if (yaw === undefined) yaw = (Y.g1 || {})[S.motion];
  if (yaw === undefined) yaw = -90;
  q[3] = Math.cos(yaw * Math.PI / 360); q[4] = 0; q[5] = 0; q[6] = Math.sin(yaw * Math.PI / 360);
  let pose = Core.fk(S.model, q, S.scales);
  q[2] += Core.floorShift(S.model, pose, S.rr);
  pose = Core.fk(S.model, q, S.scales);
  stage.applyPose(pose, S.scales, S.rr);
}

function drawFrame() {
  const clip = recOf(S.motion);
  if (!clip) { drawPreview(); return; }
  if (stage.ghost) stage.ghost.visible = false;
  $('trace').hidden = true;
  const f0 = Math.min(clip.n - 1, Math.floor(S.frame));
  const q = Core.frameQpos(clip, S.model.nq, S.roll.q_scale, f0), fr = S.frame - f0;
  if (S.smooth && fr > 1e-6 && f0 < clip.n - 1) {
    // Between two stored frames: linear joints and root place, sign-fixed
    // normalised quaternion blend for the root's attitude.
    const q1 = Core.frameQpos(clip, S.model.nq, S.roll.q_scale, f0 + 1);
    const dot = q[3] * q1[3] + q[4] * q1[4] + q[5] * q1[5] + q[6] * q1[6], sg = dot < 0 ? -1 : 1;
    for (let i = 0; i < q.length; i++) q[i] = (1 - fr) * q[i] + fr * (i >= 3 && i < 7 ? sg : 1) * q1[i];
    const qn = Math.sqrt(q[3] * q[3] + q[4] * q[4] + q[5] * q[5] + q[6] * q[6]) || 1;
    for (let i = 3; i < 7; i++) q[i] /= qn;
  }
  stage.applyPose(Core.fk(S.model, q, null), null, S.rr);
  $('scrub').max = clip.n - 1;
  $('scrub').value = Math.floor(S.frame);
  $('time').textContent = fmt(S.frame / S.roll.fps, 2) + ' / ' + fmt((clip.n - 1) / S.roll.fps, 2) + tr('unit.s', ' s');
}

function redraw() {
  if (S.mode === 'track') drawFrame();
  else if (S.mode === 'live' && !S.live.editing) drawLive();
  else drawPreview();
}

function highlight() { stage.setLit(partById(S.part).regions); }

function selectPart(id) {
  S.part = id;
  if (SPLIT) setTab('body');
  for (const c of $('parts').children) c.setAttribute('aria-pressed', c.getAttribute('data-part') === id ? 'true' : 'false');
  for (const c of $('groups').children) c.hidden = c.getAttribute('data-part') !== id;
  if (id === 'mass' && !S.showMass) { setMassView(true); S.autoMass = true; }
  else if (id !== 'mass' && S.autoMass) { setMassView(false); S.autoMass = false; }
  highlight();
  redraw();
}

function setMassView(on) {
  S.showMass = on;
  $('massBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
  $('massBtn').textContent = on ? tr('btn.mass.hide', 'Hide mass') : tr('btn.mass.show', 'Show mass');
  stage.setMassView(on);
}

function setMonitor(on) {
  S.monitor = on;
  $('monBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
  $('monBtn').textContent = on ? tr('btn.mon.hide', 'Hide monitor') : tr('btn.mon.show', 'Monitor');
  $('trace').hidden = !(on && S.mode === 'live');
  if (stage.ghost && !on) stage.ghost.visible = false;
}

// Look and toggle labels: module level so a language switch can refresh them.
function setSkin(k) {
  document.documentElement.setAttribute('data-skin', k);
  $('skinBtn').textContent = tr('btn.skin', 'Look: {v}', { v: tr('skin.' + k, k) });
}
function setSmooth(on) {
  S.smooth = on;
  $('smoothBtn').textContent = tr('btn.smooth', 'Smooth: {v}', { v: on ? tr('on', 'on') : tr('off', 'off') });
  $('smoothBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
}
function setAvoid(on) {
  S.avoid = on;
  $('avoidBtn').textContent = tr('btn.avoid', 'Arms clear: {v}', { v: on ? tr('on', 'on') : tr('off', 'off') });
  $('avoidBtn').setAttribute('aria-pressed', on ? 'true' : 'false');
}
function setHeavy(v) {
  S.heavy = v;
  $('heavyBtn').textContent = tr('btn.heavy', 'Thick = heavy: {v}', { v: [tr('btn.heavy.off', 'off'), tr('btn.heavy.on', 'on'), tr('btn.heavy.same', 'on, same motors')][v] });
  $('heavyBtn').setAttribute('aria-pressed', v ? 'true' : 'false');
}

// Render-only paths (listeners live on the containers and survive innerHTML
// replacement), so a language switch can redraw without wiring twice.
function renderParts() {
  $('parts').innerHTML = PARTS.map((p) =>
    '<button class="part" type="button" data-part="' + p.id + '" aria-pressed="' + (p.id === S.part ? 'true' : 'false') + '"><svg viewBox="0 0 24 24" aria-hidden="true"><path d="' + p.icon + '"/></svg><div><span>' + partLabel(p) + '</span><small id="cnt_' + p.id + '"></small></div></button>').join('');
}

function renderGroups() {
  $('groups').innerHTML = PARTS.map((p) => {
    const rows = p.list.map((s) =>
      '<div class="row" id="row_' + s.id + '"><div class="top2"><label for="sl_' + s.id + '">' + sliderLabel(s) + '</label><span class="val" id="val_' + s.id + '"></span></div>' +
      '<div class="track"><span class="tick" id="tick_' + s.id + '" title="' + tr('tick.title', 'the original robot') + '"></span><input type="range" id="sl_' + s.id + '" min="0" max="1000" step="1" data-slider="' + s.id + '"></div></div>').join('');
    return '<section class="partcard" data-part="' + p.id + '"' + (p.id === S.part ? '' : ' hidden') + '><header><div class="eyebrow">' + tr('part.eyebrow', 'Body part') + '</div><h2>' + partLabel(p) + '</h2><p class="hint">' + partHint(p) + '</p></header>' + rows + '</section>';
  }).join('');
}

const rangeNoteText = () => tr('rangeNote', 'Slider ranges. Each slider covers the average of the 15 training robots plus or minus three standard deviations of that quantity. The training bodies varied together, so a single slider moved on its own still gives a body inside the range, but not one the policy has seen.');

// Recompute the warped shells of a changed body (once per change, not per frame).
function reskin() {
  if (!stage.parts || !S.model) { S.skinDirty = false; return; }
  let rest = null;
  const eng = S.live.engine, n = S.model.bodies.length;
  try {
    if (S.mode === 'live' && eng && eng.restBodies && !S.live.editing) {
      if (S.live.pendingBody || S.live.busy) return; // between bodies or mid-step: next frame
      const r = eng.restBodies(S.model.bodies);
      if (r) {
        rest = { P0: [], R0: [], P1: [], A: [] };
        for (let i = 0; i < n; i++) {
          rest.P0.push([r.P0[3 * i], r.P0[3 * i + 1], r.P0[3 * i + 2]]);
          rest.P1.push([r.P1[3 * i], r.P1[3 * i + 1], r.P1[3 * i + 2]]);
          rest.R0.push(Array.prototype.slice.call(r.R0, 9 * i, 9 * i + 9));
          rest.A.push(r.A ? Array.prototype.slice.call(r.A, 9 * i, 9 * i + 9) : null);
        }
      }
    } else if (!isReal() && S.scales) {
      const p0 = Core.fk(S.model, S.model.q_stand, null), p1 = Core.fk(S.model, S.model.q_stand, S.scales);
      rest = { P0: p0.P, R0: p0.R, P1: p1.P, A: S.scales };
    }
    S.skinDirty = false;
    stage.skinApply(rest, !rest && isReal());
  } catch (err) {
    S.skinDirty = false;
    stage.skinApply(null, false);
    console.warn('skin: ' + ((err && err.message) || err));
  }
  try { redraw(); } catch (e) { /* the next frame draws */ }
}

/* ---------------- controls ---------------- */

function buildControls() {
  $('bases').innerHTML = S.cfg.bases.map((b) => '<button class="chip" type="button" data-base="' + b + '" aria-pressed="false">' + b + '</button>').join('');
  $('bases').addEventListener('click', (e) => {
    const b = e.target.getAttribute && e.target.getAttribute('data-base');
    if (b) { $('basePop').hidden = true; $('baseBtn').setAttribute('aria-expanded', 'false'); selectBase(b, true); }
  });
  $('motions').addEventListener('click', (e) => {
    const el = e.target.closest && e.target.closest('[data-motion]');
    if (!el) return;
    S.motion = el.getAttribute('data-motion');
    drawMotions();
    if (S.mode === 'live') startLive();
    else if (SOFT && S.liveReady === S.base && !S.softDone) softGo();
    else startTrack();
  });
  // Which part each slider belongs to: its named list first, then its group.
  S.partOf = {};
  PARTS.forEach((p) => { p.list = []; });
  S.cfg.sliders.forEach((sl) => {
    let home = null;
    PARTS.forEach((p) => { if (p.sliders.indexOf(sl.id) >= 0) home = p; });
    if (!home) PARTS.forEach((p) => { if (!home && p.group === sl.group) home = p; });
    home = home || PARTS[0];
    home.list.push(sl); S.partOf[sl.id] = home.id;
  });
  renderParts();
  $('parts').addEventListener('click', (e) => {
    const el = e.target.closest && e.target.closest('[data-part]');
    if (el) selectPart(el.getAttribute('data-part'));
  });
  renderGroups();
  const bodyChanged = () => { if (S.mode === 'live' && liveCan()) liveEdit(0); else toPreview(); };
  $('presets').addEventListener('click', (e) => {
    const k = e.target.getAttribute && e.target.getAttribute('data-preset'), set = k && PRESETS[k];
    if (!set) return;
    S.coords = Object.assign({}, S.cfg.base_coords[S.base]); S.randRef = null;
    S.cfg.sliders.forEach((sl) => {
      if (set[sl.id] !== undefined) { const r = sliderRange(sl); S.coords[sl.id] = r.lo + set[sl.id] * (r.hi - r.lo); }
    });
    syncSliders(); bodyChanged();
  });
  $('resetPart').addEventListener('click', () => {
    partById(S.part).list.forEach((sl) => { S.coords[sl.id] = S.cfg.base_coords[S.base][sl.id]; });
    syncSliders(); bodyChanged();
  });
  $('baseBtn').addEventListener('click', () => {
    const p = $('basePop'); p.hidden = !p.hidden;
    $('baseBtn').setAttribute('aria-expanded', p.hidden ? 'false' : 'true');
  });
  document.addEventListener('pointerdown', (e) => {
    const p = $('basePop');
    if (!p.hidden && !p.contains(e.target) && !$('baseBtn').contains(e.target)) { p.hidden = true; $('baseBtn').setAttribute('aria-expanded', 'false'); }
  });
  $('cats').addEventListener('click', (e) => {
    const c = e.target.getAttribute && e.target.getAttribute('data-cat');
    if (c) { S.cat = c; drawMotions(); }
  });
  $('aboutBtn').addEventListener('click', () => { const d = $('about'); if (d.showModal) d.showModal(); else d.setAttribute('open', ''); });
  $('aboutClose').addEventListener('click', () => { const d = $('about'); if (d.close) d.close(); else d.removeAttribute('open'); });
  $('skinBtn').addEventListener('click', () => setSkin(document.documentElement.getAttribute('data-skin') === 'arcade' ? 'studio' : 'arcade'));
  if (/[?&]skin=arcade/.test(location.search)) setSkin('arcade');
  $('groups').addEventListener('input', (e) => {
    const id = e.target.getAttribute && e.target.getAttribute('data-slider');
    if (!id) return;
    const s = S.cfg.sliders.find((x) => x.id === id), r = sliderRange(s);
    S.coords[id] = r.lo + (r.hi - r.lo) * Number(e.target.value) / 1000;
    e.target.parentNode.style.setProperty('--fill', (Number(e.target.value) / 10) + '%');
    if (Math.abs(S.coords[id] - r.base) < (r.hi - r.lo) * 0.004) S.coords[id] = r.base; // snap to the real robot
    if (S.mode === 'live' && liveCan()) { liveEdit(900); return; } // the body changes under the running policy
    toPreview();
  });
  $('groups').addEventListener('change', () => { if (S.mode === 'live' && S.live.editing) S.live.editUntil = 0; }); // the slider was let go
  $('resetBtn').addEventListener('click', () => { resetBody(); if (S.mode === 'live') liveEdit(0); else toPreview(); });
  $('randomBtn').addEventListener('click', () => {
    const c = randomCoords();
    S.cfg.sliders.forEach((s) => { const r = sliderRange(s); S.coords[s.id] = Math.max(r.lo, Math.min(r.hi, c[s.id])); });
    S.randRef = Object.assign({}, S.coords); // "Thick = heavy" measures thickness from this draw
    syncSliders();
    if (S.mode === 'live' && liveCan()) liveEdit(0); else toPreview();
  });
  $('massBtn').addEventListener('click', () => { S.autoMass = false; setMassView(!S.showMass); redraw(); });
  $('monBtn').addEventListener('click', () => { setMonitor(!S.monitor); redraw(); });
  setSmooth(S.smooth);
  setAvoid(S.avoid);
  setHeavy(S.heavy);
  // on -> off -> on, same motors -> on: from the default one click turns it off
  $('heavyBtn').addEventListener('click', () => { setHeavy([2, 0, 1][S.heavy]); refreshBody(); if (!isReal()) bodyChanged(); });
  $('avoidBtn').addEventListener('click', () => { setAvoid(!S.avoid); if (S.mode === 'live' && S.live.engine && !isReal()) liveEdit(0); });
  $('smoothBtn').addEventListener('click', () => { setSmooth(!S.smooth); if (S.mode === 'live' && S.live.engine && !S.live.busy && !S.live.editing) drawLive(); });
  if (/[?&]monitor=1/.test(location.search)) setMonitor(true);
  $('trackBtn').addEventListener('click', startTrack);
  $('liveBtn').addEventListener('click', () => {
    if (SOFT && !S.softDone) {
      if (!S.model) { S.wantLive = true; return; } // the first robot is not in yet
      if (S.live.loading) { wantLive(); return; }
      if (S.liveReady === S.base) { softGo(); return; }
      S.softDone = true; // no preload ran: the ordinary start
    }
    startLive();
  });
  $('loadChipGo').addEventListener('click', softGo);
  document.addEventListener('visibilitychange', () => { S.live.rStale = true; }); // a hidden tab draws no frames
  $('noticeReset').addEventListener('click', () => { resetBody(); startTrack(); });
  $('playBtn').addEventListener('click', () => {
    if (S.mode !== 'track' && S.mode !== 'live') { startTrack(); return; }
    setPlaying(!S.playing);
  });
  $('speedBtn').addEventListener('click', () => {
    S.speed = S.speed === 1 ? 0.5 : (S.speed === 0.5 ? 0.25 : 1);
    $('speedBtn').textContent = S.speed + 'x';
    S.live.rStale = true; // a window across two speeds reads wrong
  });
  $('scrub').addEventListener('input', (e) => {
    if (S.mode !== 'track') { if (S.mode === 'live') drawLive(); return; }
    S.frame = Number(e.target.value); setPlaying(false); drawFrame();
  });
  document.addEventListener('keydown', (e) => {
    if (e.code === 'Space' && e.target.tagName !== 'BUTTON' && e.target.tagName !== 'INPUT') {
      e.preventDefault();
      if (S.mode === 'track' || S.mode === 'live') setPlaying(!S.playing); else startTrack();
    }
  });
  $('rangeNote').textContent = rangeNoteText();
  wireExportUI(exportCtx);
}

// A random body drawn the way the training bodies were drawn: coordinate =
// mean + 1.5 sd z, z a Gaussian vector with the measured correlations halved
// toward independence (0.5 R + 0.5 I), redrawn until every |z| <= 2.
let genL = null;
function gauss() { let u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }
function randomCoords() {
  const names = GEN_CORR.names, n = names.length;
  if (!genL) { // Cholesky factor of 0.5 R + 0.5 I
    const R = [], L = [];
    for (let i = 0, k = 0; i < n; i++) {
      R.push(new Float64Array(n)); L.push(new Float64Array(n));
      for (let j = 0; j < i; j++) R[i][j] = 0.5 * GEN_CORR.tri[k++];
      R[i][i] = 1;
    }
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let t = R[i][j];
      for (let k = 0; k < j; k++) t -= L[i][k] * L[j][k];
      L[i][j] = i === j ? Math.sqrt(Math.max(t, 1e-12)) : t / L[j][j];
    }
    genL = L;
  }
  const z = new Float64Array(n), g = new Float64Array(n), by = {}, out = {};
  let ok = false;
  for (let tries = 0; tries < 2000 && !ok; tries++) {
    for (let i = 0; i < n; i++) g[i] = gauss();
    ok = true;
    for (let i = 0; i < n; i++) {
      let t = 0;
      for (let j = 0; j <= i; j++) t += genL[i][j] * g[j];
      z[i] = t;
      if (Math.abs(t) > 2) ok = false;
    }
  }
  if (!ok) for (let i = 0; i < n; i++) z[i] = Math.max(-2, Math.min(2, z[i]));
  S.cfg.sliders.forEach((s) => { by[s.id] = s; });
  for (let i = 0; i < n; i++) out[names[i]] = by[names[i]].mu + 1.5 * by[names[i]].sd * z[i];
  return out;
}

function drawMotions() {
  const order = [].concat.apply([], CATS.map((c) => c[2]));
  const rank = (m) => { const i = order.indexOf(m.id); return i < 0 ? 999 : i; };
  const here = motionsHere().slice().sort((x, y) => rank(x) - rank(y));
  const kinds = CATS.map((c) => [c[0], c[1]]).concat([['more', 'More']]).filter((c) => here.some((m) => catOf(m.id) === c[0]));
  if (!S.cat || !kinds.some((c) => c[0] === S.cat) || S.catFor !== S.motion) { S.cat = catOf(S.motion); S.catFor = S.motion; }
  $('cats').innerHTML = kinds.map((c) => '<button class="cat" type="button" data-cat="' + c[0] + '" aria-pressed="' + (c[0] === S.cat ? 'true' : 'false') + '">' + catLabel(c[0], c[1]) + '</button>').join('');
  // Every motion of this robot is offered; the ones of other kinds are hidden.
  $('motions').innerHTML = here.map((m) => {
    const r = resOf(m.id);
    const head = '<button class="motion" type="button" data-motion="' + m.id + '" aria-pressed="' + (m.id === S.motion ? 'true' : 'false') + '"' + (catOf(m.id) === S.cat ? '' : ' hidden') + '><span class="name">' + motionLabel(m) + '</span>';
    if (!r) return head + '<span class="tagline">' + motionTag(m) + '</span></button>';
    return head + '<span class="dots"><span class="dot' + (r[0] ? '' : ' fail') + '" title="' + (r[0] ? tr('dot.pass', 'tracking: pass') : tr('dot.fail', 'tracking: fail')) + '"></span></span></button>';
  }).join('');
}

function syncSliders() {
  S.cfg.sliders.forEach((s) => {
    const r = sliderRange(s), share = (S.coords[s.id] - r.lo) / (r.hi - r.lo);
    $('sl_' + s.id).value = Math.round(1000 * share);
    $('sl_' + s.id).parentNode.style.setProperty('--fill', (100 * share) + '%');
    $('tick_' + s.id).style.left = 'calc(8px + (100% - 16px) * ' + ((r.base - r.lo) / (r.hi - r.lo)) + ')';
  });
}

function resetBody() {
  S.coords = Object.assign({}, S.cfg.base_coords[S.base]); S.randRef = null;
  syncSliders();
}

function setPlaying(on) {
  S.playing = on;
  $('playBtn').textContent = on ? tr('btn.pause', 'Pause') : tr('btn.play', 'Play');
}

function toPreview() {
  S.mode = 'preview';
  setPlaying(false);
  $('notice').hidden = true;
  $('time').textContent = tr('time.standing', 'standing pose');
  refreshBody();
  drawPreview();
}

// Live mode, body being changed: the simulator is rebuilt (and the reference
// retargeted) once, when the slider is let go or has rested for a while.
function liveEdit(wait) {
  const L = S.live;
  L.pendingBody = true; L.editing = true; L.editUntil = performance.now() + wait;
  refreshBody();
  $('time').textContent = tr('time.standing', 'standing pose');
  drawPreview();
}

/* ---------------- live simulation ---------------- */

function moved(group) {
  return S.cfg.sliders.some((s) => s.group === group && Math.abs(S.coords[s.id] - S.cfg.base_coords[S.base][s.id]) > 1e-9);
}
function geomLive() { const ix = S.live.index; return !!(ix && ix.geometry && ix.geometry.indexOf(S.base) >= 0); }
function hasLive() { const ix = S.live.index; return !!(ix && ix.bodies && ix.bodies.indexOf(S.base) >= 0); }
function liveCan() { return hasLive() && (!moved('geometry') || geomLive()); }

// The sliders, as ratios to the real robot, into the running simulation.
function applyLiveBody() {
  const eng = S.live.engine;
  if (!eng || !eng.E) return;
  try {
    eng.selfAvoid = S.avoid;
    if (isReal()) eng.setBody(null, null);
    else { const r = ratios(Core.targets(bodyCoords(), S.cfg.laws), S.t0); eng.setBody(r.q, r.e); }
    eng.__bodyKey = JSON.stringify(bodyCoords());
    $('notice').hidden = true;
  } catch (err) { showNotice('notice.bodyBuild', 'This body could not be built in the simulator: {err}', { err: (err && err.message) || err }); }
}
// Notices remember their key so a language switch can retranslate them.
function liveNote(key, en, params) {
  const e = $('liveNote'), s = key ? tr(key, en, params) : '';
  S.liveNoteArgs = key ? [key, en, params] : null;
  e.textContent = s; e.hidden = !s;
}
function showNotice(key, en, params) {
  S.noticeArgs = [key, en, params];
  $('noticeText').textContent = tr(key, en, params);
  $('notice').hidden = false;
}

// The loading screen over the stage (#boot), or the small chip when SOFT.
const Boot = {
  t0: 0, shown: false,
  show() {
    if (SOFT) { this.t0 = Date.now(); this.shown = true; $('loadChip').hidden = false; this.progress(0, 0); placeBanners(); return; }
    const e = $('boot'); this.t0 = Date.now(); this.shown = true;
    e.hidden = false; e.classList.remove('out'); e.classList.remove('ready');
    $('bootTitle').textContent = tr('boot.title', 'Loading the simulator');
    for (const li of $('bootSteps').children) { li.className = ''; li.lastElementChild.textContent = ''; }
    this.progress(0, 0);
  },
  step(key, state, detail) {
    if (!this.shown) return;
    if (SOFT) {
      if (key === 'robot' && state === 'on') {
        $('loadChipText').textContent = tr('chip.loadingRobot', 'Loading the robot for live simulation') + (S.wantLive ? tr('chip.startsWhenLoaded', ' · starts when loaded') : '');
        $('loadChipText').dataset.want = S.wantLive ? '1' : '';
      }
      return;
    }
    const li = $('bootSteps').querySelector('[data-step="' + key + '"]');
    if (!li) return;
    li.className = state;
    if (detail !== undefined) li.lastElementChild.textContent = detail;
  },
  progress(frac, mb) {
    if (!this.shown) return;
    frac = Math.max(0, Math.min(1, frac));
    if (SOFT) {
      $('loadChipBar').style.width = (100 * frac).toFixed(1) + '%';
      S.loadPct = Math.round(100 * frac);
      $('loadChipText').textContent = tr('chip.loadingPct', 'Loading live simulation · {p} %', { p: Math.round(100 * frac) }) + (S.wantLive ? tr('chip.startsWhenLoaded', ' · starts when loaded') : '');
      $('loadChipText').dataset.want = S.wantLive ? '1' : '';
      return;
    }
    $('bootProg').style.width = (100 * frac).toFixed(1) + '%';
    $('bootPct').textContent = Math.round(100 * frac);
    if (mb !== undefined) $('bootMb').textContent = fmt(mb, 0) + ' MB';
  },
  // Resolves when the screen has gone; it stays up at least 1.6 s so a cached
  // load does not flash.
  done() {
    if (!this.shown) return Promise.resolve();
    if (SOFT) { this.shown = false; $('loadChip').hidden = true; return Promise.resolve(); }
    const e = $('boot');
    this.progress(1);
    return new Promise((res) => {
      setTimeout(() => {
        $('bootTitle').textContent = tr('boot.ready', 'Ready'); e.classList.add('ready');
        setTimeout(() => { e.classList.add('out'); this.shown = false; setTimeout(() => { e.hidden = true; }, 750); res(); }, 550);
      }, Math.max(0, 1600 - (Date.now() - this.t0)));
    });
  },
  hide() { this.shown = false; $('boot').hidden = true; $('loadChip').hidden = true; }
};

// The two libraries and the shared policy, all from local files.
function loadLive() {
  const L = S.live, F = L.index.files;
  if (L.mods) return Promise.resolve();
  if (L.loadP) return L.loadP;
  let got = 0;
  const total = L.index.download_mb;
  Boot.show();
  ['sim', 'rt', 'pol'].forEach((k) => Boot.step(k, 'on'));
  const tickP = () => Boot.progress(0.9 * got / total, got);
  const mark = (key, mb) => (x) => { Boot.step(key, 'ok', fmt(mb, 1) + ' MB'); return x; };
  const bin = (name) => fetch('data/' + name).then((r) => { if (!r.ok) throw new Error(name + ': HTTP ' + r.status); return r.arrayBuffer(); })
    .then((b) => { got += b.byteLength / 1e6; tickP(); return b; });
  const url = (name) => new URL('data/' + name, document.baseURI).href;
  // A graph file arrives as JSON parts with base64 inside.
  const graph = (names) => Promise.all(names.map((n) => getJSON('data/' + n).then((j) => {
    const u = Core.decodeBytes(j.b64);
    got += j.b64.length / 1e6; tickP();
    return u;
  }))).then((us) => {
    let n = 0, o = 0;
    us.forEach((u) => { n += u.length; });
    const all = new Uint8Array(n);
    us.forEach((u) => { all.set(u, o); o += u.length; });
    return all;
  });
  const B = L.index.bytes || {};
  const mb = (names) => [].concat(names).reduce((n, x) => n + (B[x] || 0) / 1e6, 0);
  L.loadP = Promise.all([
    import(url(F.mujoco_js)), import(url(F.ort_js)),
    bin(F.mujoco_wasm).then(mark('sim', mb(F.mujoco_wasm))),
    bin(F.ort_wasm).then(mark('rt', mb(F.ort_wasm))),
    graph(F.policy).then(mark('pol', mb(F.policy)))
  ]).then((a) => {
    const ort = a[1];
    ort.env.wasm.numThreads = 1;
    ort.env.wasm.wasmBinary = a[3];
    ort.env.wasm.wasmPaths = { mjs: url(F.ort_glue) };
    Boot.step('compile', 'on'); Boot.progress(0.92);
    const opt = { executionProviders: ['wasm'] };
    return Promise.all([a[0].default({ wasmBinary: a[2] }), ort.InferenceSession.create(a[4], opt)]).then((b) => {
      L.mods = { mujoco: b[0], ort, policy: b[1], opt };
      Boot.step('compile', 'ok'); Boot.progress(0.96);
    });
  }).catch((e) => { L.loadP = null; throw e; });
  return L.loadP;
}

// The robot's live file, fetched once and kept whole (the export path reuses it).
function liveJson(base) {
  const L = S.live;
  return L.raw[base] || (L.raw[base] = getJSON('data/live_' + base + '.json'));
}

// The simulator of one robot, made once and kept.
function liveEngine(base) {
  const L = S.live;
  const cached = L.engines[base];
  // Only reuse a real engine. A stale or partial module load can leave a
  // non-engine in the cache; drop it so the robot is rebuilt rather than reused.
  if (cached && typeof cached.setClip === 'function') return Promise.resolve(cached);
  if (cached) delete L.engines[base];
  if (Boot.shown) Boot.step('robot', 'on'); else liveNote('livenote.robot', 'Loading the robot and its reference motions ...');
  return liveJson(base).then((j) => {
    // The observation and goal computation is a small graph of its own per robot.
    const u = Core.decodeBytes(j.frontend_onnx_b64);
    return L.mods.ort.InferenceSession.create(u, L.mods.opt).then((fe) => {
      const eng = new LiveEngine(L.mods.mujoco, L.mods.ort, j, L.mods.policy, fe);
      eng.__base = base;
      return (L.engines[base] = eng);
    });
  });
}

function startLive() {
  const L = S.live;
  if (!S.model || L.loading) { S.toastOnLive = false; return; }
  if (L.busy) { setTimeout(startLive, 30); return; }
  if (!L.index || L.index.bodies.indexOf(S.base) < 0) {
    S.toastOnLive = false;
    showNotice('notice.liveBodies', 'Live simulation in the browser is prepared for {a} so far. For {b} the recording is available.',
      { a: L.index ? L.index.bodies.join(', ') : tr('notice.liveBodies.none', 'no robot'), b: S.base });
    return;
  }
  if (!liveCan()) {
    S.toastOnLive = false;
    showNotice('notice.massOnly', 'On {base} live simulation follows the mass and motor sliders only. Reset the geometry sliders to run live.', { base: S.base });
    return;
  }
  $('notice').hidden = true;
  L.loading = true; L.editing = false; L.pendingBody = false; // the body as it is now is applied below
  const base = S.base;
  loadLive().then(() => liveEngine(base)).then((eng) => {
    // A motion this robot has no reference for: carried over from the robot that has it.
    const m = motionOf(S.motion);
    if (S.base !== base || !m || !m.carry || m.carry === base || eng.clips.some((c) => c.clip === m.id)) return eng;
    if (Boot.shown) Boot.step('robot', 'on'); else liveNote('livenote.retarget', 'Retargeting this motion from {a} to {b} ...', { a: m.carry, b: base });
    L.sources = L.sources || {};
    return (L.sources[m.carry] || (L.sources[m.carry] = liveJson(m.carry).then((j) =>
      ({ body: j.body, joints: j.joints, xml: j.xml, qadr: j.qadr, tr: j.tr, q0n: j.q0n, geom: j.geom, clips: j.clips })
    )).then((j) => { eng.carryFrom(j, [m.id]); return eng; }));
  }).then((eng) => {
    Boot.step('robot', 'ok', base);
    return Boot.done().then(() => eng);
  }).then((eng) => {
    L.loading = false; liveNote();
    $('liveBtn').classList.remove('cta');
    if (S.base !== base) return;
    let ci = -1;
    eng.clips.forEach((c, i) => { if (c.clip === S.motion) ci = i; });
    if (ci < 0) { S.toastOnLive = false; showNotice('notice.noRef', 'This motion has no reference prepared for live simulation on {base}.', { base }); return; }
    // Guard against a mismatched module load (e.g. a reload mid-rebuild pairing a
    // new page with an old simulator): fail with a clear, fixable message instead
    // of a cryptic "setClip is not a function", and clear the bad cache entry.
    if (typeof eng.setClip !== 'function') {
      delete L.engines[base];
      throw new Error(tr('err.module', 'the simulator module loaded incompletely. Hard-reload the page (Ctrl+Shift+R) and start live again.'));
    }
    L.engine = eng; eng.setClip(ci);
    applyLiveBody();
    eng.ms = { frontend: 0, policy: 0, physics: 0, n: 0 };
    S.mode = 'live'; L.acc = 0; L.hold = 0;
    refreshBody(); drawLive();
    cam.target.x = S.rootScene[0]; cam.target.z = S.rootScene[2];
    setPlaying(true);
    L.rClear = true; // the speed read-out: a new robot or body, the old figure goes
    if (S.toastOnLive) { S.toastOnLive = false; toast(tr('toast.live', 'Now simulating live in your browser')); }
  }).catch((e) => { S.toastOnLive = false; L.loading = false; liveNote(); Boot.hide(); fail(tr('err.liveStart', 'Live simulation could not start: {err}', { err: (e && e.message) || e })); });
}

// SOFT: download and start the simulator of the robot shown while its
// recording plays; switch later (softGo). A robot switched during the download
// gets its own file loaded next.
function softPreload() {
  const L = S.live, base = S.base;
  if (L.loading || S.softDone || !base || !liveCan()) return;
  L.loading = true;
  if (L.mods) Boot.show(); // the libraries are in: the chip shows the robot's own file
  loadLive().then(() => liveEngine(base)).then(() => {
    L.loading = false; liveNote();
    return Boot.done();
  }).then(() => {
    if (S.softDone) return;
    if (S.base !== base) { softPreload(); return; } // switched meanwhile: that robot next
    S.liveReady = base;
    // Go now if the visitor asked for live or changed the body; otherwise the
    // chip stays, says when the switch comes and offers to start now.
    if (S.wantLive || S.mode !== 'track') softGo(); else readyChip();
  }).catch((e) => { L.loading = false; liveNote(); Boot.hide(); fail(tr('err.liveStart', 'Live simulation could not start: {err}', { err: (e && e.message) || e })); });
}

function hideReadyChip() {
  const c = $('loadChip');
  if (!c.classList.contains('ready')) return;
  c.hidden = true; c.classList.remove('ready'); $('loadChipGo').hidden = true;
}

function wantLive() {
  S.wantLive = true;
  const el = $('loadChipText');
  if (!$('loadChip').hidden && el.dataset.want !== '1') { el.textContent += tr('chip.startsWhenLoaded', ' · starts when loaded'); el.dataset.want = '1'; }
}

function readyChip() {
  const c = $('loadChip');
  c.classList.add('ready'); c.hidden = false; $('loadChipGo').hidden = false;
  S.readyLeft = undefined; readyTick(); placeBanners();
}

// From tick() while the chip waits: seconds until the recording's end starts
// live simulation.
function readyTick() {
  if (!S.liveReady || S.softDone || $('loadChip').hidden || !$('loadChip').classList.contains('ready')) return;
  if (S.liveReady !== S.base) return;
  if (S.mode !== 'track') { softGo(); return; } // body changed during the countdown
  const clip = recOf(S.motion);
  let left = null;
  if (Tour.on) {
    if (S.readyLeft !== 'tour') { S.readyLeft = 'tour'; $('loadChipText').textContent = tr('chip.ready', 'Live simulation ready'); }
    return;
  }
  if (S.playing && clip) left = Math.max(0, Math.ceil((clip.n - 1 - S.frame) / S.roll.fps / S.speed + 1 - S.hold));
  if (left === S.readyLeft) return;
  S.readyLeft = left;
  $('loadChipText').textContent = tr('chip.ready', 'Live simulation ready') + (left === null ? '' :
    (window.innerWidth < 600 ? tr('chip.startsIn', ' · starts in {n} s', { n: left }) : tr('chip.startsAtEnd', ' · starts when this motion ends, in {n} s', { n: left })));
}

function softGo() {
  hideReadyChip();
  if (S.softDone) return;
  S.softDone = true; S.wantLive = false;
  S.toastOnLive = liveCan();
  startLive();
}

function toast(t) {
  const e = $('toast');
  e.textContent = t; e.hidden = false; e.classList.remove('out');
  liveBadge(); placeBanners();
  clearTimeout(toast.t);
  toast.t = setTimeout(() => {
    e.classList.add('out');
    toast.t = setTimeout(() => { e.hidden = true; liveBadge(); }, 600);
  }, 3500);
}

// After the notice fades, a small standing label in its place while the
// simulation runs live.
function liveBadge() {
  const b = $('liveBadge');
  if (b) {
    const was = b.hidden;
    b.hidden = !(SOFT && S.mode === 'live' && $('toast').hidden);
    if (was && !b.hidden) placeBanners();
  }
}

// Achieved speed of live simulation, in the status pill when slower than real
// time. Wall clock, in 3 s windows; a new window whenever the motion restarts,
// the robot changes or the simulation stood still on purpose.
function liveRate() {
  const L = S.live, eng = L.engine, f = eng.f, now = performance.now();
  const fresh = L.rEng !== eng || L.rfl === undefined || f < L.rfl || L.rStale;
  if (L.rClear || L.rEng !== eng) {
    L.rClear = false; L.rWarm = true;
    $('liveBadgeText').textContent = tr('badge.text', 'Live simulation in your browser');
  }
  L.rEng = eng; L.rfl = f; L.rStale = false;
  if (fresh || eng.done || !S.playing) { L.rf0 = f; L.rt0 = now; return; }
  if (now - L.rt0 < 3000) return;
  const r = (f - L.rf0) / 50 / ((now - L.rt0) / 1000) / S.speed, p = $('livePill');
  L.rf0 = f; L.rt0 = now;
  if (L.rWarm) { L.rWarm = false; return; }
  if (p) p.textContent = r < 0.95 ? tr('pill.liveSlow', 'Live: simulated in this tab, {r}× real time on this computer', { r: fmt(r, r < 0.1 ? 2 : 1) }) : tr('pill.live', 'Live: simulated in this tab');
  $('liveBadgeText').textContent = tr('badge.text', 'Live simulation in your browser') + (r < 0.95 ? tr('badge.slow', ' · {r}× real time', { r: fmt(r, r < 0.1 ? 2 : 1) }) : '');
}

// The simulator's state now, copied: the drawn links and, with the monitor on,
// the reference's links.
function liveSnap() {
  const eng = S.live.engine, sim = eng.drawBodies ? eng.drawBodies(S.model.bodies) : null;
  if (!sim) return null;
  const ghost = S.monitor && eng.ghostBodies ? eng.ghostBodies(S.model.bodies, true) : null;
  return { sim: stage.snapOf(sim), ghost: ghost ? stage.snapOf(ghost) : null, f: eng.f };
}

// Show the simulator's state as it is now, and start the between-steps buffer
// again from it.
function drawLive() {
  const eng = S.live.engine;
  const sim = eng.drawBodies ? eng.drawBodies(S.model.bodies) : null;
  if (sim) stage.applySim(sim, S.rr);
  else { const sc = isReal() ? null : S.scales; stage.applyPose(Core.fk(S.model, eng.readPose(), sc), sc, S.rr); }
  const ghost = S.monitor && sim && eng.ghostBodies ? eng.ghostBodies(S.model.bodies, true) : null;
  if (stage.ghost) stage.ghost.visible = !!ghost;
  if (ghost) stage.placeGhost(ghost);
  S.live.buf = sim ? [{ sim: stage.snapOf(sim), ghost: ghost ? stage.snapOf(ghost) : null, f: eng.f }] : [];
  S.live.alpha = 0;
  liveReadouts();
}

function liveReadouts() {
  const eng = S.live.engine, c = eng.clips[eng.ci];
  $('trace').hidden = !S.monitor;
  if (S.monitor) stage.monitorTrace(eng, fmt);
  $('scrub').max = c.frames - 1;
  $('scrub').value = eng.f;
  $('time').textContent = fmt(eng.f / 50, 2) + ' / ' + fmt((c.frames - 1) / 50, 2) + tr('unit.s', ' s');
  const hud = $('liveHud');
  if (hud && eng.ms.n) {
    hud.textContent = tr('hud.main', 'joints {deg} deg off the reference, pelvis height error {cm} cm, {ms} ms per step',
      { deg: fmt(eng.jointError() * 57.2958, 1), cm: fmt(eng.err[0] * 100, 1), ms: fmt((eng.ms.frontend + eng.ms.policy + eng.ms.physics) / eng.ms.n, 1) }) +
      (eng.failed >= 0 ? tr('hud.failed', ', failed at {t} s', { t: fmt(eng.failed / 50, 2) }) + (eng.selfDeeper > 0.02 ? tr('hud.overlap', ' (links of this body overlap by {mm} mm at the start, which alone can make a motion fail)', { mm: fmt(1000 * eng.selfDeeper, 0) }) : '') : '') +
      (c.carried ? tr('hud.carried', ', reference carried over from {from} in {s} s', { from: c.carried.from, s: fmt(c.carried.ms / 1000, 2) }) : '') +
      (c.ik ? tr('hud.ik', ', reference retargeted in {s} s', { s: fmt(c.ik.ms / 1000, 2) }) : (c.ikError ? tr('hud.ikFail', ', retargeting failed (simple refit used)') : ''));
    hud.className = 'pill' + (eng.failed >= 0 ? ' bad' : '');
  }
}

function tickLive(dt) {
  const L = S.live, eng = L.engine;
  if (S.smooth && L.buf.length) { tickLiveSmooth(dt); return; }
  if (eng.done) {
    L.hold += dt;
    if (L.hold > 1.0 && !L.busy) { eng.reset(); L.hold = 0; L.acc = 0; drawLive(); }
    return;
  }
  if (L.busy) return;
  L.acc = Math.min(3, L.acc + dt * 50 * S.speed);
  const n = Math.floor(L.acc);
  if (n < 1) return;
  L.acc -= n; L.busy = true;
  const run = (k) => k ? eng.step().then(() => run(k - 1)) : Promise.resolve();
  run(n)
    .then(() => { L.busy = false; if (S.mode === 'live' && L.engine === eng) drawLive(); })
    .catch((e) => { L.busy = false; setPlaying(false); fail(tr('err.liveStop', 'Live simulation stopped: {err}', { err: (e && e.message) || e })); });
}

// The screen shows the pose between buf[0] and buf[1], alpha of the way. The
// simulation is kept one step ahead, so the picture is 20 to 40 ms behind the
// simulator and no screen frame repeats or skips a step. On a slow machine the
// picture waits at buf[1]: the motion slows down.
function tickLiveSmooth(dt) {
  const L = S.live, eng = L.engine, buf = L.buf, adv = Math.min(3, dt * 50 * S.speed);
  if (buf.length >= 2) L.alpha += adv;
  while (L.alpha >= 1 && buf.length >= 3) { buf.shift(); L.alpha -= 1; }
  if (L.alpha > 1) L.alpha = 1;
  const ended = eng.done && !L.busy && (buf.length < 2 || (buf.length === 2 && L.alpha >= 1));
  if (ended) {
    L.hold += dt;
    if (L.hold > 1.0) { eng.reset(); L.hold = 0; L.acc = 0; drawLive(); }
    return;
  }
  if (buf.length >= 2) stage.applyLiveMix(buf[0], buf[1], L.alpha);
  const want = 2 + Math.max(1, Math.ceil(adv));
  if (!L.busy && !eng.done && buf.length < want) {
    L.busy = true;
    const run = () => eng.step().then(() => {
      if (S.mode !== 'live' || L.engine !== eng) return;
      const sn = liveSnap();
      if (sn) L.buf.push(sn);
      liveReadouts();
      if (L.buf === buf && !eng.done && buf.length < want && !L.pendingBody) return run();
    });
    run().then(() => { L.busy = false; })
      .catch((e) => { L.busy = false; setPlaying(false); fail(tr('err.liveStop', 'Live simulation stopped: {err}', { err: (e && e.message) || e })); });
  }
}

/* ---------------- recorded playback ---------------- */

function startTrack() {
  if (!S.model || !S.roll) return;
  if (!recOf(S.motion)) {
    // No stored recording: simulate it live instead of stopping on a notice.
    if (liveCan()) {
      toPreview();
      if (SOFT && !S.softDone) {
        if (S.liveReady === S.base) { softGo(); return; }
        if (S.live.loading) { wantLive(); return; }
        S.softDone = true;
      }
      startLive(); return;
    }
    showNotice('notice.noRec', 'This motion has no stored recording. Press "Launch live simulation" to simulate it in your browser.');
    S.mode = 'preview'; refreshBody(); drawPreview();
    return;
  }
  if (!isReal()) {
    showNotice('notice.recOriginal', 'The recording exists for the original robot only. {rest}', { rest: liveCan() ? tr('notice.pressLive', 'Press "Launch live simulation" to simulate this body in your browser.') :
      (hasLive() ? tr('notice.geomPreview', 'On this robot, changed proportions are a shape preview only.') : tr('notice.bodyPreview', 'On this robot, a changed body is a shape preview only.')) });
    return;
  }
  $('notice').hidden = true;
  S.mode = 'track';
  S.frame = 0; S.hold = 0; S.acc = 0;
  refreshBody();
  drawFrame();
  cam.target.x = S.rootScene[0]; cam.target.z = S.rootScene[2];
  setPlaying(true);
}

function selectBase(base, autoplay) {
  const ticket = ++S.loading;
  for (const c of $('bases').children) c.setAttribute('aria-pressed', c.getAttribute('data-base') === base ? 'true' : 'false');
  const p = S.cache[base] ? Promise.resolve(S.cache[base]) : Promise.all([getJSON('data/base_' + base + '.json'), getJSON('data/roll_' + base + '.json')]).then((a) => {
    Object.keys(a[1].clips).forEach((k) => {
      const c = a[1].clips[k];
      c.rootArr = Core.asF32(c.root); c.restArr = Core.asI16(c.rest);
      c.root = null; c.rest = null;
    });
    S.cache[base] = a;
    return a;
  });
  return p.then((a) => {
    if (ticket !== S.loading) return;
    S.base = base; S.model = a[0]; S.roll = a[1];
    if (!motionsHere().some((m) => m.id === S.motion)) S.motion = S.cfg.motions[4].id;
    S.t0 = Core.targets(S.cfg.base_coords[base], S.cfg.laws);
    stage.buildRobot(S.model);
    $('baseName').textContent = base;
    resetBody();
    drawMotions();
    S.mode = 'preview';
    refreshBody();
    drawPreview();
    selectPart(S.part || 'legs');
    S.realRoot = S.rootScene[1]; // the real robot stands here: the camera is set from it
    cam.target.set(S.rootScene[0], 1.2 * S.realRoot, S.rootScene[2]); cam.jump = true;
    if (autoplay && !reduce) startTrack(); else toPreview();
    if (SOFT && !S.softDone && S.live.index && S.liveReady !== base) { hideReadyChip(); autoLive(S.live.index); }
  }).catch((e) => { fail(tr('err.robot', 'Could not load robot {base}: {err}', { base, err: e.message })); });
}

/* ---------------- loop ---------------- */

function tick(now) {
  requestAnimationFrame(tick);
  frame(now);
}

function frame(now) {
  const dt = Math.min(0.1, (now - (S.last || now)) / 1000);
  S.last = now;
  if (S.mode === 'track' && S.playing && recOf(S.motion)) {
    const clip = recOf(S.motion);
    if (S.frame >= clip.n - 1) {
      S.hold += dt;
      if (S.hold > 1.0) { S.frame = 0; S.hold = 0; if (SOFT && S.liveReady === S.base && !S.softDone && !Tour.on) softGo(); }
    } else {
      S.frame = Math.min(clip.n - 1, S.frame + dt * S.roll.fps * S.speed);
    }
    drawFrame();
  }
  if (SOFT) readyTick();
  if (S.mode === 'live' && S.live.pendingBody && !S.live.busy && S.live.engine && !(now < S.live.editUntil)) {
    S.live.pendingBody = false; S.live.editing = false;
    applyLiveBody();
    S.live.acc = 0; S.live.hold = 0;
    refreshBody(); S.skinDirty = true; reskin(); drawLive();
  }
  if (S.mode === 'live' && S.playing && S.live.engine && !S.live.editing) { tickLive(dt); if (SOFT) liveRate(); }
  else S.live.rStale = true;
  if (S.skinDirty) reskin(); // before the picture: the shells of the body as it is now
  if (S.rootScene && !cam.hold) {
    const k = 1 - Math.exp(-dt * 4);
    cam.target.x += (S.rootScene[0] - cam.target.x) * k;
    cam.target.z += (S.rootScene[2] - cam.target.z) * k;
    // The camera does not answer to the sliders: distance and look-at height
    // are set once per robot from the real robot's size. Only a body that goes
    // down to the floor pulls the view down with it.
    const real = S.realRoot || S.rootScene[1];
    cam.target.y += (Math.min(1.9, Math.max(0.22, 1.2 * (S.mode === 'preview' ? real : Math.min(real, S.rootScene[1] + 0.3 * real)))) - cam.target.y) * k;
    const want = cam.fixed ? cam.fixed : Math.max(1.5, Math.min(14, 4.2 * Math.max(0.9, Math.min(2.2, 1.32 * real / 0.79)) * cam.zoom));
    if (cam.jump) { cam.dist = want; cam.jump = false; } else cam.dist += (want - cam.dist) * k;
  }
  if (stage.parts && S.hlT !== undefined) {
    S.hlT += dt;
    const glow = (S.mode === 'preview' ? 0.03 : 0) + 0.45 * Math.exp(-S.hlT * 2.2);
    if (glow !== S.hlLast) { S.hlLast = glow; stage.setGlow(glow); }
  }
  stage.present(cam);
}

/* ---------------- motion export ---------------- */

// A scratch simulator for export when the playback engine is not on this body.
async function exportEngine() {
  const key = JSON.stringify(bodyCoords());
  const live = S.live.engine;
  if (live && live.__base === S.base && live.__bodyKey === key) return live;
  if (S.exportEng && S.exportEng.__key === key && S.exportEng.__base === S.base) return S.exportEng;
  if (!S.live.index) throw new Error(tr('err.liveIndex', 'the live simulation index did not load'));
  await loadLive();
  const j = await liveJson(S.base);
  const L = S.live;
  const fe = await L.mods.ort.InferenceSession.create(Core.decodeBytes(j.frontend_onnx_b64), L.mods.opt);
  if (S.exportEng) {
    const old = S.exportEng, seen = new Set();
    for (const o of [old.data, old.model, old.data0, old.model0, old.ikd0, old.ikd1, old.gd]) {
      if (o && !seen.has(o)) { seen.add(o); try { o.delete(); } catch (e) {} }
    }
    try { old.frontend.release(); } catch (e) {}
    S.exportEng = null;
  }
  const eng = new LiveEngine(L.mods.mujoco, L.mods.ort, j, L.mods.policy, fe);
  if (!isReal()) {
    const r = ratios(Core.targets(bodyCoords(), S.cfg.laws), S.t0);
    eng.setBody(r.q, r.e);
  }
  eng.__key = key; eng.__base = S.base;
  S.exportEng = eng;
  return eng;
}

async function exportClip(eng, m) {
  let ci = eng.clips.findIndex((c) => c.clip === m.id);
  if (ci < 0 && m.carry && m.carry !== S.base) {
    const j = await liveJson(m.carry);
    eng.carryFrom({ body: j.body, joints: j.joints, xml: j.xml, qadr: j.qadr, tr: j.tr, q0n: j.q0n, geom: j.geom, clips: j.clips }, [m.id]);
    ci = eng.clips.findIndex((c) => c.clip === m.id);
  }
  if (ci < 0) return null;
  if (eng.geomOn) eng.fitClip(ci);
  return eng.clips[ci];
}

const exportCtx = { S, motionOf, motionsHere, recOf, isReal, bodyCoords, engine: exportEngine, clip: exportClip };

/* ---------------- split layout ---------------- */

// Move the existing controls (their handlers travel with them) into a viewer
// column and a two-tab editor column.
function splitLayout() {
  const app = document.querySelector('.app'), dock = document.querySelector('.dock');
  const mk = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html) e.innerHTML = html; return e; };
  const sec = (label, nodes, key) => {
    const d = mk('section', 'esec');
    if (label) { const lb = mk('div', 'eyebrow elab', label); if (key) lb.setAttribute('data-i18n', key); d.appendChild(lb); }
    nodes.forEach((n) => d.appendChild(n));
    return d;
  };
  app.classList.add('split');
  const viewer = mk('section', 'viewer'); viewer.setAttribute('aria-label', 'Viewer');
  app.insertBefore(viewer, document.querySelector('.stagewrap'));
  viewer.appendChild(document.querySelector('.stagewrap'));
  ['liveNote', 'err', 'notice'].forEach((id) => document.querySelector('.stagewrap').appendChild($(id)));
  viewer.appendChild($('status'));
  const bar = dock.querySelector('.bar'); viewer.appendChild(bar);
  bar.appendChild($('exportPop')); // the export popover opens above the bar here
  $('liveBtn').textContent = tr('split.live', 'Live simulation'); $('trackBtn').textContent = tr('split.track', 'Recording');
  $('liveBtn').title = tr('split.live.title', 'The policy moves the robot here and now, in this tab');
  $('trackBtn').title = tr('split.track.title', 'A recording of the original robot made in our simulation');
  $('liveBtn').classList.add('seg'); $('trackBtn').classList.add('seg');
  const tog = (ids) => { const d = mk('div', 'etog'); ids.forEach((id) => d.appendChild($(id))); return d; };
  const ed = mk('aside', 'editor card'); ed.setAttribute('aria-label', 'Editor');
  const tabs = mk('div', 'etabs', '<button type="button" role="tab" data-tab="body" aria-selected="true" data-i18n="tab.body">Body</button><button type="button" role="tab" data-tab="motion" aria-selected="false" data-i18n="tab.motion">Motion</button>');
  tabs.id = 'etabs'; tabs.setAttribute('role', 'tablist');
  const pb = mk('div', 'epane'), pm = mk('div', 'epane');
  pb.id = 'paneBody'; pm.id = 'paneMotion';
  pb.setAttribute('role', 'tabpanel'); pm.setAttribute('role', 'tabpanel'); pm.hidden = true;
  $('baseBtn').hidden = true;
  pb.appendChild(sec('Robot', [$('bases')], 'sec.robot'));
  pb.appendChild(sec('', [$('presets')]));
  pb.appendChild(sec('Body part', [$('parts'), document.querySelector('.side')], 'part.eyebrow'));
  pb.appendChild(tog(['massBtn', 'heavyBtn']));
  pm.appendChild(sec('', [dock.querySelector('.motionrow')]));
  pm.appendChild(tog(['monBtn', 'avoidBtn', 'smoothBtn']));
  ed.appendChild(tabs); ed.appendChild(pb); ed.appendChild(pm);
  app.insertBefore(ed, dock);
  dock.hidden = true;
  tabs.addEventListener('click', (e) => { const t = e.target.getAttribute && e.target.getAttribute('data-tab'); if (t) setTab(t); });
  // on a phone the tab bar sticks right under the viewer: keep its height current
  const setVH = () => document.documentElement.style.setProperty('--viewer-h', viewer.offsetHeight + 'px');
  new ResizeObserver(setVH).observe(viewer); setVH();
  S.tab = 'body';
  // phone: the playback bar leads the Motion tab; wider: it sits under the view
  const mq = window.matchMedia ? window.matchMedia('(max-width: 900px)') : null;
  const placeBar = () => { if (mq && mq.matches) { if (bar.parentNode !== pm) pm.insertBefore(bar, pm.firstChild); } else if (bar.parentNode !== viewer) viewer.appendChild(bar); };
  placeBar();
  if (mq) { if (mq.addEventListener) mq.addEventListener('change', placeBar); else if (mq.addListener) mq.addListener(placeBar); }
}

function setTab(t) {
  if (!SPLIT || S.tab === t) return;
  S.tab = t;
  for (const b of $('etabs').children) b.setAttribute('aria-selected', b.getAttribute('data-tab') === t ? 'true' : 'false');
  $('paneBody').hidden = t !== 'body'; $('paneMotion').hidden = t !== 'motion';
  if (getComputedStyle(document.querySelector('.viewer')).position === 'sticky') {
    const ed = document.querySelector('.editor').getBoundingClientRect(), top = parseFloat(getComputedStyle($('etabs')).top) || 0;
    if (ed.top < top) window.scrollTo(0, window.scrollY + ed.top - top);
  } else $(t === 'body' ? 'paneBody' : 'paneMotion').scrollTop = 0;
}

/* ---------------- interface language ---------------- */

// Re-render every piece of text the page owns, without a reload. The static
// HTML goes through applyStatic; the rest is redrawn from state.
function refreshLangTexts() {
  $('langBtn').textContent = getLang() === 'zh' ? 'EN' : '中文';
  $('langBtn').title = tr('lang.title', 'Switch to Chinese');
  setSkin(document.documentElement.getAttribute('data-skin') || 'studio');
  setSmooth(S.smooth); setAvoid(S.avoid); setHeavy(S.heavy);
  setMassView(S.showMass); setMonitor(S.monitor);
  setPlaying(S.playing);
  $('liveBtn').textContent = SPLIT ? tr('split.live', 'Live simulation') : tr('btn.live', 'Launch live simulation');
  $('trackBtn').textContent = SPLIT ? tr('split.track', 'Recording') : tr('btn.track', 'Play the recording');
  if (SPLIT) {
    $('liveBtn').title = tr('split.live.title', 'The policy moves the robot here and now, in this tab');
    $('trackBtn').title = tr('split.track.title', 'A recording of the original robot made in our simulation');
  }
  $('liveBadgeText').textContent = tr('badge.text', 'Live simulation in your browser');
  if (S.cfg && S.model) {
    renderParts(); renderGroups();
    for (const c of $('groups').children) c.hidden = c.getAttribute('data-part') !== S.part;
    syncSliders();
    drawMotions();
    refreshBody();
    $('rangeNote').textContent = rangeNoteText();
    if (S.noticeArgs && !$('notice').hidden) $('noticeText').textContent = tr.apply(null, S.noticeArgs);
    if (S.liveNoteArgs && !$('liveNote').hidden) $('liveNote').textContent = tr.apply(null, S.liveNoteArgs);
    if (S.mode === 'track') drawFrame();
    else if (S.mode === 'live' && S.live.engine && !S.live.editing) liveReadouts();
    else $('time').textContent = tr('time.standing', 'standing pose');
    if (Boot.shown) Boot.progress((S.loadPct || 0) / 100);
    S.readyLeft = undefined; readyTick();
  }
  applyStatic();
}

function initLang() {
  $('langBtn').addEventListener('click', () => setLang(getLang() === 'zh' ? 'en' : 'zh'));
  onLang(refreshLangTexts);
  refreshLangTexts();
}

/* ---------------- start ---------------- */

// Open into live simulation while the recording plays behind the loading
// chip. Not when the browser asks to save data, asks for reduced motion, or
// the address has ?live=0.
function autoLive(ix) {
  const save = navigator.connection && navigator.connection.saveData;
  if (!ix || S.mode === 'live' || S.live.loading || S.softDone) return;
  if (!S.wantLive && (save || reduce || /[?&]live=0/.test(location.search))) return;
  if (!liveCan()) return;
  if (SOFT) softPreload(); else startLive();
}

try { stage.init(); } catch (e) { fail(tr('err.3d', 'This browser could not start the 3D view: {err}', { err: e.message })); }
applyStatic(); // static Chinese before the first fetch, so nothing flashes English

// Theme and skin changes reach the 3D scene too.
new MutationObserver(() => { stage.applyTheme(); highlight(); stage.resize(); })
  .observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme', 'data-skin'] });
if (window.matchMedia) {
  const mq = window.matchMedia('(prefers-color-scheme: dark)');
  const onScheme = () => { if (!document.documentElement.getAttribute('data-theme')) stage.applyTheme(); };
  if (mq.addEventListener) mq.addEventListener('change', onScheme);
}
const themeQ = location.search.match(/[?&]theme=(light|dark)/);
if (themeQ) document.documentElement.setAttribute('data-theme', themeQ[1]);

const canvas = $('stage');
new ResizeObserver(() => stage.resize()).observe(canvas);
new ResizeObserver(() => stage.resize()).observe(document.querySelector('.dock'));
canvas.addEventListener('pointerdown', (e) => {
  cam.drag = { x: e.clientX, y: e.clientY }; cam.down = { x: e.clientX, y: e.clientY };
  canvas.setPointerCapture(e.pointerId); canvas.style.cursor = 'grabbing';
});
canvas.addEventListener('pointermove', (e) => {
  if (!cam.drag) return;
  cam.az -= (e.clientX - cam.drag.x) * 0.008;
  cam.el = Math.max(-0.05, Math.min(1.4, cam.el + (e.clientY - cam.drag.y) * 0.006));
  cam.drag = { x: e.clientX, y: e.clientY };
});
const camUp = () => { cam.drag = null; canvas.style.cursor = 'grab'; };
canvas.addEventListener('pointerup', (e) => {
  const d = cam.down;
  camUp();
  if (d && Math.abs(e.clientX - d.x) + Math.abs(e.clientY - d.y) < 6) {
    const region = stage.pickAt(e.clientX, e.clientY);
    if (region) for (const p of PARTS) if (p.regions.indexOf(region) >= 0) { selectPart(p.id); return; }
  }
});
canvas.addEventListener('pointercancel', camUp);
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  if (cam.fixed) { cam.zoom = cam.fixed / 4.2; cam.fixed = 0; }
  cam.zoom = Math.max(0.4, Math.min(3, cam.zoom * Math.exp(e.deltaY * 0.001)));
}, { passive: false });

getJSON('data/config.json').then((cfg) => {
  S.cfg = cfg; // all 15 training robots are offered
  // The motion playing when the page opens: Hip-hop slides, the one candidate
  // that passed on every robot and recipe body in testing.
  S.motion = cfg.motions.some((m) => m.id === 'm12') ? 'm12' : cfg.motions[4].id;
  buildControls();
  const ixP = getJSON('data/live_index.json').then((ix) => { S.live.index = ix; $('liveBtn').hidden = false; return ix; }).catch(() => null);
  wireTour();
  if (SPLIT) splitLayout();
  initLang();
  return selectBase(cfg.bases[0], true).then(() => { ixP.then(autoLive); tourMaybe(); });
}).then(() => { requestAnimationFrame(tick); }).catch((e) => { fail(tr('err.pageData', 'Could not load the page data: {err}', { err: e.message })); });

// A small hook for automated checks.
window.demoHook = {
  state: S, cam, stage,
  step(dt) { frame((S.last || 0) + dt * 1000); },
  reset() { resetBody(); toPreview(); }
};
