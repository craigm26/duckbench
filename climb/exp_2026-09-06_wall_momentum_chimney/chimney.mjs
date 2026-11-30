// EXP C — CAN THE DUCK CHIMNEY? Two facing surfaces a leg-splay apart: the north
// wall and block_a turned into a 200 kg slab. Own rig (robust.mjs's setup, with
// the model edited BEFORE the rig is built). Test: spawn the duck ABOVE the floor
// between the faces with legs splayed and pressing; if it grips, the trunk stays
// up; if not it lands on the floor (drop test). Plus a from-the-floor push-up.
import load from 'mujoco'; import * as ort from 'onnxruntime-node'; import fs from 'node:fs';
import { makeLoop } from '/home/craigm26/projects/duckbench/site/duckloop.mjs';
import { STAIR_Y } from '/home/craigm26/projects/duckbench/site/stairs.js';
import { makeClimbRig, optsOf } from '/home/craigm26/projects/duckbench/sim/climb_score.mjs';
const S = process.env.S;
const C = JSON.parse(fs.readFileSync('duckkit-constants.json', 'utf8'));
const { HOME, LO, HI, buildObs, projectedGravity, command, findDuckJoints } = makeLoop(C);
const mj = await load();
mj.FS.writeFile('/r.mjb', new Uint8Array(fs.readFileSync('scene.mjb')));
const model = mj.MjModel.mj_loadBinary('/r.mjb', new mj.MjVFS());
const WALL_FACE = STAIR_Y + 0.145;                       // wall_n inner face (y)
// ---- turn block_a into a slab: x half 0.08 at x=0.02, y half 0.02, z half 0.12, 200 kg
let BG = -1, BB = -1; for (let g = 0; g < model.ngeom; g++) if ((model.geom(g).name || '') === 'block_a_geom') { BG = g; BB = model.geom_bodyid[g]; }
const GAP = +(process.env.GAP || 0.200);                 // wall face to slab face
const slabFaceY = WALL_FACE - GAP, slabY = slabFaceY - 0.02;
model.geom_size[BG * 3] = 0.08; model.geom_size[BG * 3 + 1] = 0.02; model.geom_size[BG * 3 + 2] = 0.12;
model.geom_friction[BG * 3] = 1.0;
const m0 = model.body_mass[BB]; model.body_mass[BB] = 200; for (let k = 0; k < 3; k++) model.body_inertia[BB * 3 + k] *= 200 / m0 * 36;
let qadr = -1; for (let j = 0; j < model.njnt; j++) if ((model.jnt(j).name || '') === 'block_a_free') qadr = model.jnt_qposadr[j];
if (process.env.NOSLAB) { /* leave block where it is: control */ } else { model.qpos0[qadr] = 0.02; model.qpos0[qadr + 1] = slabY; model.qpos0[qadr + 2] = 0.12; }
const data = new mj.MjData(model); const D = findDuckJoints(model);
const stand = await ort.InferenceSession.create('./BEST_alpha_stand.onnx');
const RIG = makeClimbRig({ mj, model, data, D, HOME, LO, HI, buildObs, projectedGravity, command, tickHz: C.tickHz,
  async run(obs) { const r = await stand.run({ obs: new ort.Tensor('float32', obs, [1, 61]) }); return r.actions.data; } });
const SIDE = (WALL_FACE + slabFaceY) / 2 - STAIR_Y;      // duck centred in the gap
const idx = Object.fromEntries(C.jointNames.filter(n => n !== 'mouth').map((n, i) => [n, i]));
function pose(roll, ext) { const p = HOME.slice();
  p[idx.left_hip_roll] = +roll; p[idx.right_hip_roll] = -roll;   // +L/-R = feet OUTWARD (FK-measured)
  // ext 0 = HOME crouch, 1 = legs straight (hip pitch/knee/ankle to 0)
  for (const s of ['left', 'right']) for (const j of ['hip_pitch', 'knee', 'ankle']) p[idx[`${s}_${j}`]] = HOME[idx[`${s}_${j}`]] * (1 - ext);
  return p; }
const mean = (a, f) => a.reduce((s, c) => s + f(c), 0) / a.length;
async function run(name, j, { drop, rise = 0.02 }) {
  const o = optsOf(j);
  const E = await RIG.runEpisode(j.keyframes, o, rise, 'policy', { drop, fmul: 1.0, isolate: true, stepCount: 1 });
  const T = E.atTrackEnd || {}; const n = Math.max(E.ticks, 1);
  const fz = f => (f && f.z !== undefined) ? Math.round(f.z * 1000) : (Array.isArray(f) ? Math.round(f[2] * 1000) : null);
  const row = { name, gap_m: GAP, drop, z0_mm: Math.round(E.z0Settle * 1000), maxZ_mm: Math.round(E.maxZ * 1000),
    zTrackEnd_mm: T.z !== undefined ? Math.round(T.z * 1000) : null, lfootZ_mm: fz(T.lfoot), rfootZ_mm: fz(T.rfoot),
    zTerminal_mm: E.terminal && E.terminal.spawn ? Math.round(E.terminal.spawn.z * 1000) : null,
    wallFrac: +(E.wallTicks / n).toFixed(2), wallBearFrac: +(E.wallBearTicks / n).toFixed(2), maxAbsDY_mm: Math.round(E.maxAbsDY * 1000),
    upFrac: +(E.upTicks / n).toFixed(2), maxTq: +E.maxTq.toFixed(4), feetHighMax: E.feetHighMax };
  console.log(JSON.stringify(row)); return row; }
const rows = [];
// (1) DROP TEST: spawn 60 mm above standing height, legs already splayed+straight, hold 2 s. Floor at z=0; standing trunk ~116 mm.
for (const roll of [0.30, 0.38]) for (const ext of [0, 0.5, 1]) {
  const P = pose(roll, ext);
  const j = { keyframes: [{ t: 0.02, pose: P }, { t: 2.0, pose: P }], blend: 1.0, gap: 0.09, side: SIDE, approach: 0, settleTicks: 0, spawnPose: P, isolate: true, stepCount: 1 };
  rows.push(await run(`drop roll=${roll} ext=${ext}`, j, { drop: 0.20 }));
}
// (2) PUSH-UP FROM THE FLOOR: settle at HOME, splay to the faces, then extend the legs.
for (const roll of [0.30, 0.38]) {
  const j = { keyframes: [{ t: 0.3, pose: pose(0.20, 0) }, { t: 0.6, pose: pose(roll, 0) }, { t: 1.0, pose: pose(roll, 1) }, { t: 2.0, pose: pose(roll, 1) }],
              blend: 1.0, gap: 0.09, side: SIDE, approach: 0, isolate: true, stepCount: 1 };
  rows.push(await run(`pushup roll=${roll}`, j, { drop: 0.12 }));
}
fs.writeFileSync(`${S}/exp/C_results_gap${GAP}${process.env.NOSLAB ? '_noslab' : ''}.json`, JSON.stringify({ generated: new Date().toISOString(), gap: GAP, side: SIDE, noslab: !!process.env.NOSLAB, rows }, null, 2));
console.log('DONE C');
