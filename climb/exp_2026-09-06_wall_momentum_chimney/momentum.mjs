// EXP B — MOMENTUM. Inject a forward velocity at spawn (no settle) into the
// 5-of-9 vault and see what it buys in trunk peak height and clears.
// Variant "asis": keyframes untouched (first at t=0.30 s, stand policy in between).
// Variant "now":  keyframes shifted so the launch begins at t=0.02 s.
import fs from 'node:fs';
import { scoreRobust } from '/home/craigm26/projects/duckbench/climb/robust.mjs';
const S = process.env.S;
const BASE = 'best_r6_ceilvaultC_60mm.json';
const VX = [0, 0.15, 0.30, 0.60, 1.00, 2.00];
const out = { generated: new Date().toISOString(), base: BASE, rows: [] };
const mean = (a, f) => a.reduce((s, c) => s + f(c), 0) / a.length;
for (const variantName of ['asis', 'now']) for (const vx of VX) {
  const j = JSON.parse(fs.readFileSync('/home/craigm26/projects/duckbench/climb/' + BASE, 'utf8'));
  j.settleTicks = 0; j.spawnVel = { free: [vx, 0, 0, 0, 0, 0] }; j.note = `EXP B ${variantName} vx=${vx}`;
  if (variantName === 'now') { const t0 = j.keyframes[0].t - 0.02; j.keyframes = j.keyframes.map(k => ({ ...k, t: +(k.t - t0).toFixed(4) })); }
  const p = `${S}/exp/B_${variantName}_vx${vx}.json`; fs.writeFileSync(p, JSON.stringify(j, null, 2));
  const r = await scoreRobust(p, { rise: 0.060, core: true, skipBounds: true });
  const c = r.cells;
  const row = { variant: variantName, vx, kCore: r.kCore, kCoreStable: r.kCoreStable, meanReward: +r.meanRewardCore.toFixed(3),
    honest: c.map(x => x.crit.honest ? 1 : 0).join(''),
    z0Settle_mm: +(mean(c, x => x.z0Settle) * 1000).toFixed(1), maxZ_mm: +(mean(c, x => x.maxZ) * 1000).toFixed(1),
    maxZ_cells_mm: c.map(x => Math.round(x.maxZ * 1000)).join('/'),
    maxX_mm: +(mean(c, x => x.maxX) * 1000).toFixed(1), maxAbsDY_mm: +(mean(c, x => x.maxAbsDY) * 1000).toFixed(1),
    upFrac: +mean(c, x => x.upFrac).toFixed(2), maxTq: +Math.max(...c.map(x => x.maxTq)).toFixed(4) };
  out.rows.push(row); console.log(JSON.stringify(row));
  fs.writeFileSync(`${S}/exp/B_results.json`, JSON.stringify(out, null, 2));
}
console.log('DONE B');
