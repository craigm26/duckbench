// EXP C3 — CHIMNEY WITH THE SERVOS SATURATED. Target hip roll = HI (0.38) while
// the faces stop the legs earlier, so the position servo pushes at its limit.
// Per-tick instrument: trunk z, both-face contact, hip-roll actuator force.
import load from 'mujoco'; import fs from 'node:fs';
import { makeLoop } from '/home/craigm26/projects/duckbench/site/duckloop.mjs';
import { STAIR_Y, findStairJoints, clearStairs } from '/home/craigm26/projects/duckbench/sim/climb_score.mjs';
const C = JSON.parse(fs.readFileSync('duckkit-constants.json', 'utf8'));
const { HOME, LO, HI, findDuckJoints } = makeLoop(C);
const mj = await load(); mj.FS.writeFile('/r.mjb', new Uint8Array(fs.readFileSync('scene.mjb')));
const model = mj.MjModel.mj_loadBinary('/r.mjb', new mj.MjVFS());
const WALL_FACE = STAIR_Y + 0.145;
let BG = -1, BB = -1, WG = -1, LF = -1, RF = -1, qadr = -1;
for (let g = 0; g < model.ngeom; g++) { const n = model.geom(g).name || ''; if (n === 'block_a_geom') { BG = g; BB = model.geom_bodyid[g]; } if (n === 'wall_n') WG = g; if (n === 'left_foot_collision') LF = g; if (n === 'right_foot_collision') RF = g; }
for (let j = 0; j < model.njnt; j++) if ((model.jnt(j).name || '') === 'block_a_free') qadr = model.jnt_qposadr[j];
model.geom_size[BG * 3] = 0.10; model.geom_size[BG * 3 + 1] = 0.02; model.geom_size[BG * 3 + 2] = 0.15; model.geom_friction[BG * 3] = +(process.env.MU || 1.0);
model.geom_friction[WG * 3] = +(process.env.MU || 1.0);
const FR = +(process.env.FR || 1); if (FR !== 1) for (let a = 0; a < model.nu; a++) { model.actuator_forcerange[a * 2] *= FR; model.actuator_forcerange[a * 2 + 1] *= FR; }
const JR = +(process.env.JR || 0); if (JR) for (let j = 0; j < model.njnt; j++) if (/hip_roll/.test(model.jnt(j).name || '')) { model.jnt_range[j * 2] = -JR; model.jnt_range[j * 2 + 1] = JR; }
model.body_mass[BB] = 50; for (let k = 0; k < 3; k++) model.body_inertia[BB * 3 + k] = 1.0;
const data = new mj.MjData(model); const D = findDuckJoints(model); const ADDR = findStairJoints(model);
const idx = Object.fromEntries(C.jointNames.filter(n => n !== 'mouth').map((n, i) => [n, i]));
function pose(roll, ext) { const p = HOME.slice(); p[idx.left_hip_roll] = roll; p[idx.right_hip_roll] = -roll;
  for (const s of ['left', 'right']) for (const j of ['hip_pitch', 'knee', 'ankle']) p[idx[`${s}_${j}`]] = HOME[idx[`${s}_${j}`]] * (1 - ext); return p; }
const dist = (a, b) => mj.mj_geomDistance(model, data, a, b, 0.05, null);
const dt = model.opt.timestep, SUB = Math.round(1 / 50 / dt);
const DUCKB = []; for (let b = 0; b < model.nbody; b++) if (/hip|leg|ankle|foot|trunk|neck|head|jaw|knee|bearing|yaw/.test(model.body(b).name)) DUCKB.push(b);
function run(gap, rollSpawn, rollTarget, ext, slab = true) {
  mj.mj_resetData(model, data); clearStairs(data, ADDR);
  const slabFace = WALL_FACE - gap;
  data.qpos[qadr] = 0.02; data.qpos[qadr + 1] = slab ? slabFace - 0.02 : 0.40; data.qpos[qadr + 2] = 0.15;
  const y = (WALL_FACE + slabFace) / 2;
  const P0 = pose(rollSpawn, ext), PT = pose(rollTarget, ext);
  data.qpos[D.freeQpos] = 0.02; data.qpos[D.freeQpos + 1] = y; data.qpos[D.freeQpos + 2] = 0.17; data.qpos[D.freeQpos + 3] = 1;
  for (let k = 4; k < 7; k++) data.qpos[D.freeQpos + k] = 0;
  for (let i = 0; i < 14; i++) { data.qpos[D.qpos[i]] = P0[i]; data.ctrl[i] = Math.min(Math.max(PT[i], LO[i]), HI[i]); }
  const SAT = +(process.env.SAT || 0); if (SAT) { data.ctrl[idx.left_hip_roll] = rollTarget + SAT; data.ctrl[idx.right_hip_roll] = -(rollTarget + SAT); }
  mj.mj_forward(model, data);
  let low = 1e9; for (let g = 0; g < model.ngeom; g++) if (DUCKB.includes(model.geom_bodyid[g])) low = Math.min(low, data.geom_xpos[g * 3 + 2] - model.geom_rbound[g]);
  data.qpos[D.freeQpos + 2] += 0.03 - low; mj.mj_forward(model, data);
  const spawnZ = data.qpos[D.freeQpos + 2];
  const fz = g => data.geom_xpos[g * 3 + 2];
  let both = 0, above90 = 0, maxF = 0, minGapAny = 1e9, trace = [];
  const T = 150;
  for (let tick = 0; tick < T; tick++) {
    for (let s = 0; s < SUB; s++) mj.mj_step(model, data);
    const dW = Math.min(dist(LF, WG), dist(RF, WG)), dS = Math.min(dist(LF, BG), dist(RF, BG));
    if (dW < 0.002 && dS < 0.002) both++;
    minGapAny = Math.min(minGapAny, Math.max(dW, dS));
    const z = data.qpos[D.freeQpos + 2]; if (z > 0.09) above90++;
    maxF = Math.max(maxF, Math.abs(data.actuator_force[idx.left_hip_roll]), Math.abs(data.actuator_force[idx.right_hip_roll]));
    if (tick % 25 === 24) trace.push(Math.round(z * 1000));
  }
  const zEnd = data.qpos[D.freeQpos + 2];
  const row = { gap_mm: Math.round(gap * 1000), rollSpawn, rollTarget, ext, slab, spawnZ_mm: Math.round(spawnZ * 1000), zEnd_mm: Math.round(zEnd * 1000), feetZ_mm: [Math.round(fz(LF) * 1000), Math.round(fz(RF) * 1000)],
    rollL_rad: +data.qpos[D.qpos[idx.left_hip_roll]].toFixed(3), bothFaces_ticks: both, above90_ticks: above90, of: T, maxRollF_Nm: +maxF.toFixed(3), minWorstFaceGap_mm: +(minGapAny * 1000).toFixed(1),
    HANGS: zEnd > 0.09 && Math.min(fz(LF), fz(RF)) > 0.02, z_trace: trace.join('>') };
  console.log(JSON.stringify(row)); return row; }
const rows = [];
const GAPS = (process.env.GAPS || '0.150,0.155,0.160,0.165,0.170,0.175,0.180,0.185,0.190').split(',').map(Number); const EXTS = (process.env.EXTS || '0,0.5').split(',').map(Number);
for (const ext of EXTS) for (const gap of GAPS) rows.push(run(gap, +(process.env.ROLL0 || 0.20), HI[idx.left_hip_roll], ext));
console.log('controls: no slab; and target = spawn (no squeeze) at 170');
rows.push(run(0.170, 0.20, HI[idx.left_hip_roll], 0, false)); rows.push(run(0.170, 0.20, 0.20, 0));
fs.writeFileSync(process.env.S + `/exp/C3_results_mu${process.env.MU || 1}_sat${process.env.SAT || 0}_${process.env.TAG || 'default'}.json`, JSON.stringify({ generated: new Date().toISOString(), rows }, null, 2));
console.log('DONE C3');
