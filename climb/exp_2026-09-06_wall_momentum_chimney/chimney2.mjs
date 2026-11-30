// EXP C2 — STATIC CHIMNEY HANG, measured directly. Duck spawned in the air
// between the north wall and a 200 kg slab, legs splayed and pressing, ctrl held.
// Per run: does the trunk stay up, are the feet off the floor, is each foot
// touching its face, what are the hip-roll actuator forces.
import load from 'mujoco'; import fs from 'node:fs';
import { makeLoop } from '/home/craigm26/projects/duckbench/site/duckloop.mjs';
import { STAIR_Y, findStairJoints, clearStairs } from '/home/craigm26/projects/duckbench/sim/climb_score.mjs';
const C = JSON.parse(fs.readFileSync('duckkit-constants.json', 'utf8'));
const { HOME, LO, HI, findDuckJoints } = makeLoop(C);
const mj = await load(); mj.FS.writeFile('/r.mjb', new Uint8Array(fs.readFileSync('scene.mjb')));
const model = mj.MjModel.mj_loadBinary('/r.mjb', new mj.MjVFS());
const WALL_FACE = STAIR_Y + 0.145;
let BG = -1, BB = -1, WG = -1, LF = -1, RF = -1, FLOOR = -1, qadr = -1;
for (let g = 0; g < model.ngeom; g++) { const n = model.geom(g).name || ''; if (n === 'block_a_geom') { BG = g; BB = model.geom_bodyid[g]; } if (n === 'wall_n') WG = g; if (n === 'left_foot_collision') LF = g; if (n === 'right_foot_collision') RF = g; if (n === 'floor') FLOOR = g; }
for (let j = 0; j < model.njnt; j++) if ((model.jnt(j).name || '') === 'block_a_free') qadr = model.jnt_qposadr[j];
model.geom_size[BG * 3] = 0.10; model.geom_size[BG * 3 + 1] = 0.02; model.geom_size[BG * 3 + 2] = 0.15; model.geom_friction[BG * 3] = 1.0;
const m0 = model.body_mass[BB]; model.body_mass[BB] = 50; for (let k = 0; k < 3; k++) model.body_inertia[BB * 3 + k] = 1.0;
const data = new mj.MjData(model); const D = findDuckJoints(model); const ADDR = findStairJoints(model);
const idx = Object.fromEntries(C.jointNames.filter(n => n !== 'mouth').map((n, i) => [n, i]));
const ACT = {}; for (let a = 0; a < model.nu; a++) ACT[model.actuator(a).name || a] = a;
function pose(roll, ext) { const p = HOME.slice(); p[idx.left_hip_roll] = roll; p[idx.right_hip_roll] = -roll;
  for (const s of ['left', 'right']) for (const j of ['hip_pitch', 'knee', 'ankle']) p[idx[`${s}_${j}`]] = HOME[idx[`${s}_${j}`]] * (1 - ext); return p; }
const dist = (a, b) => mj.mj_geomDistance(model, data, a, b, 0.05, null);
const dt = model.opt.timestep, SUB = Math.round(1 / 50 / dt);
function run(gap, roll, ext, slab, z0 = 0.17) {
  mj.mj_resetData(model, data); clearStairs(data, ADDR);
  const slabFace = WALL_FACE - gap;
  if (slab) { data.qpos[qadr] = 0.02; data.qpos[qadr + 1] = slabFace - 0.02; data.qpos[qadr + 2] = 0.15; }
  else { data.qpos[qadr] = 0.30; data.qpos[qadr + 1] = 0.40; data.qpos[qadr + 2] = 0.15; }
  const y = (WALL_FACE + slabFace) / 2;
  const P = pose(roll, ext);
  data.qpos[D.freeQpos] = 0.02; data.qpos[D.freeQpos + 1] = y; data.qpos[D.freeQpos + 2] = z0; data.qpos[D.freeQpos + 3] = 1;
  for (let k = 4; k < 7; k++) data.qpos[D.freeQpos + k] = 0;
  for (let i = 0; i < 14; i++) { data.qpos[D.qpos[i]] = P[i]; data.ctrl[i] = Math.min(Math.max(P[i], LO[i]), HI[i]); }
  mj.mj_forward(model, data);
  const fz = g => data.geom_xpos[g * 3 + 2];
  // lowest duck geom -> 30 mm above the floor
  let low = 1e9; for (let g = 0; g < model.ngeom; g++) { const b = model.body(model.geom_bodyid[g]).name; if (/hip|leg|ankle|foot|trunk|neck|head|jaw|knee|bearing|yaw/.test(b)) low = Math.min(low, data.geom_xpos[g * 3 + 2] - model.geom_rbound[g]); }
  data.qpos[D.freeQpos + 2] += 0.03 - low; mj.mj_forward(model, data);
  const spawnZ = data.qpos[D.freeQpos + 2], footY = [data.geom_xpos[LF * 3 + 1] - y, data.geom_xpos[RF * 3 + 1] - y].map(v => Math.round(v * 1000)), nconSpawn = data.ncon;
  const rec = { t: [], z: [], lfz: [], rfz: [], dLW: [], dRW: [], dLS: [], dRS: [], fRollL: [], fRollR: [] };
  let touchBothTicks = 0, ticks = 0;
  for (let tick = 0; tick < 100; tick++) {
    for (let s = 0; s < SUB; s++) mj.mj_step(model, data);
    ticks++;
    const dLW = dist(LF, WG), dRW = dist(RF, WG), dLS = dist(LF, BG), dRS = dist(RF, BG);
    const onWall = Math.min(dLW, dRW) < 0.002, onSlab = Math.min(dLS, dRS) < 0.002;
    if (onWall && onSlab) touchBothTicks++;
    if (tick % 20 === 19) { rec.t.push((tick + 1) / 50); rec.z.push(+(data.qpos[D.freeQpos + 2] * 1000).toFixed(0)); rec.lfz.push(+(fz(LF) * 1000).toFixed(0)); rec.rfz.push(+(fz(RF) * 1000).toFixed(0));
      rec.dLW.push(+(dLW * 1000).toFixed(0)); rec.dRW.push(+(dRW * 1000).toFixed(0)); rec.dLS.push(+(dLS * 1000).toFixed(0)); rec.dRS.push(+(dRS * 1000).toFixed(0));
      rec.fRollL.push(+data.actuator_force[idx.left_hip_roll].toFixed(2)); rec.fRollR.push(+data.actuator_force[idx.right_hip_roll].toFixed(2)); }
  }
  const zEnd = data.qpos[D.freeQpos + 2] * 1000, ok = zEnd > 0.6 * spawnZ * 1000 && Math.min(fz(LF), fz(RF)) > 0.02;
  const row = { gap_mm: Math.round(gap * 1000), roll, ext, slab, spawnZ_mm: Math.round(spawnZ * 1000), footY_mm: footY, nconSpawn, zEnd_mm: Math.round(zEnd), lfz_mm: Math.round(fz(LF) * 1000), rfz_mm: Math.round(fz(RF) * 1000), bothFaces_frac: +(touchBothTicks / ticks).toFixed(2),
    wallD_mm: Math.min(...rec.dLW, ...rec.dRW), slabD_mm: Math.min(...rec.dLS, ...rec.dRS), rollF_Nm: [Math.max(...rec.fRollL.map(Math.abs)), Math.max(...rec.fRollR.map(Math.abs))].map(v => +v.toFixed(3)), HANGS: ok, z_trace: rec.z.join('>') };
  console.log(JSON.stringify(row)); return row; }
const rows = [];
console.log('control: no slab, splayed, in the air -> should just land');
rows.push(run(0.20, 0.38, 1, false));
for (const ext of [0, 1]) for (const roll of [0.30, 0.38]) for (const gap of [0.15, 0.16, 0.17, 0.18, 0.19, 0.20, 0.21, 0.22]) rows.push(run(gap, roll, ext, true));
console.log('sign control: feet INWARD at gap 0.20');
rows.push(run(0.20, -0.38, 1, true));
fs.writeFileSync(process.env.S + '/exp/C2_results.json', JSON.stringify({ generated: new Date().toISOString(), rows }, null, 2));
console.log('DONE C2');
