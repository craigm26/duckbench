// EXP A — WALL AS A GUIDE. Re-score the three best 60 mm vaults with the spawn
// slid toward the north wall (wall face at STAIR_Y + 0.145). Nothing else changes.
// Then a basin probe: ±1 control tick (20 ms) on every keyframe, at the file's
// own side and at the best wall side.
import fs from 'node:fs';
import { scoreRobust, STAIR_Y } from '/home/craigm26/projects/duckbench/climb/robust.mjs';
const S = process.env.S;
const FILES = ['best_r6_ceilvaultC_60mm.json', 'best_r6_ceilvault_60mm.json', 'best_r3_vault_60mm.json'];
const SIDES = [-0.02, 0, 0.02, 0.04, 0.06, 0.08, 0.09, 0.10, 0.11, 0.12, 0.13, 0.14, 0.15];
const out = { generated: new Date().toISOString(), wallFace_from_STAIR_Y_m: 0.145, rows: [], probes: [] };
const mean = (a, f) => a.reduce((s, c) => s + f(c), 0) / a.length;
function variant(base, mut, tag) {
  const j = JSON.parse(fs.readFileSync('/home/craigm26/projects/duckbench/climb/' + base, 'utf8'));
  mut(j); j.bounds = { side: [-0.02, 0.20] }; j.note = `EXP A variant ${tag} of ${base}`;
  const p = `${S}/exp/A_${base.replace('.json','')}_${tag}.json`; fs.writeFileSync(p, JSON.stringify(j, null, 2)); return p;
}
async function score(p) {
  const r = await scoreRobust(p, { rise: 0.060, core: true, skipBounds: true });
  const c = r.cells;
  return { kCore: r.kCore, kCoreStable: r.kCoreStable, meanReward: +r.meanRewardCore.toFixed(3),
           honest: c.map(x => x.crit.honest ? 1 : 0).join(''),
           wallFrac: +mean(c, x => x.wallFrac).toFixed(3), wallBearFrac: +mean(c, x => x.wallBearFrac).toFixed(3),
           maxAbsDY_mm: +(mean(c, x => x.maxAbsDY) * 1000).toFixed(1), maxZ_mm: +(mean(c, x => x.maxZ) * 1000).toFixed(1),
           maxX_mm: +(mean(c, x => x.maxX) * 1000).toFixed(1), maxTq: +Math.max(...c.map(x => x.maxTq)).toFixed(4) };
}
for (const f of FILES) {
  const own = JSON.parse(fs.readFileSync('/home/craigm26/projects/duckbench/climb/' + f, 'utf8')).side || 0;
  let best = null;
  for (const side of SIDES) {
    const p = variant(f, j => { j.side = side; }, `side${side.toFixed(3)}`);
    const r = await score(p);
    const row = { file: f, ownSide: own, side, ...r };
    out.rows.push(row); console.log(JSON.stringify(row));
    if (!best || r.kCoreStable > best.r.kCoreStable || (r.kCoreStable === best.r.kCoreStable && r.meanReward > best.r.meanReward)) best = { side, r };
  }
  // basin probe at the file's own side and at the best wall-side
  for (const side of [...new Set([own, best.side])]) for (const dt of [-0.02, 0, 0.02]) {
    const p = variant(f, j => { j.side = side; j.keyframes = j.keyframes.map(k => ({ ...k, t: Math.max(0, k.t + dt) })); }, `side${side.toFixed(3)}_dt${dt}`);
    const r = await score(p);
    const row = { file: f, side, dt_s: dt, ...r }; out.probes.push(row); console.log('PROBE ' + JSON.stringify(row));
  }
  fs.writeFileSync(`${S}/exp/A_results.json`, JSON.stringify(out, null, 2));
}
console.log('DONE A');
