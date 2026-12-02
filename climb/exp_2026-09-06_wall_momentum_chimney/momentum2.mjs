// EXP B2 — MOMENTUM, DONE RIGHT. settleTicks=0 alone kills the vault (B showed
// 0/9 at vx=0), so inject the velocity into a SETTLED stance instead: run a
// HOME hold under the stand policy, take the rig's own handoff state at the end,
// spawn the vault from that state with settleTicks=0, and add vx to the free
// x velocity. Control = same handoff, vx=0.
import fs from 'node:fs';
import { scoreRobust, scoreCell, HOME } from '/home/craigm26/projects/duckbench/climb/robust.mjs';
const S = process.env.S;
const BASE = JSON.parse(fs.readFileSync('/home/craigm26/projects/duckbench/climb/best_r6_ceilvaultC_60mm.json', 'utf8'));
const hold = { ...BASE, keyframes: [{ t: 0.3, pose: HOME.slice() }, { t: 0.5, pose: HOME.slice() }], note: 'B2 settle hold' };
const hp = `${S}/exp/B2_hold.json`; fs.writeFileSync(hp, JSON.stringify(hold));
const H = await scoreCell(hp, { rise: 0.060, skipBounds: true });
const T = H.terminal;
console.log('handoff', JSON.stringify({ spawn: T.spawn, free: T.spawnVel.free.map(v => +v.toFixed(3)), z0Settle: H.z0Settle }));
const out = { generated: new Date().toISOString(), handoff: T, rows: [] };
const mean = (a, f) => a.reduce((s, c) => s + f(c), 0) / a.length;
for (const variantName of ['asis', 'now']) for (const vx of [0, 0.15, 0.30, 0.60, 1.00, 2.00]) {
  const j = { ...BASE, settleTicks: 0, spawn: T.spawn, spawnQuat: T.spawnQuat, spawnPose: T.spawnPose,
              spawnLastAction: T.spawnLastAction, spawnVel: { free: T.spawnVel.free.slice(), joint: T.spawnVel.joint.slice() },
              note: `B2 ${variantName} vx=${vx}` };
  j.spawnVel.free[0] += vx;
  if (variantName === 'now') { const t0 = j.keyframes[0].t - 0.02; j.keyframes = j.keyframes.map(k => ({ ...k, t: +(k.t - t0).toFixed(4) })); }
  const p = `${S}/exp/B2_${variantName}_vx${vx}.json`; fs.writeFileSync(p, JSON.stringify(j));
  const r = await scoreRobust(p, { rise: 0.060, core: true, skipBounds: true });
  const c = r.cells;
  const row = { variant: variantName, vx, kCore: r.kCore, kCoreStable: r.kCoreStable, meanReward: +r.meanRewardCore.toFixed(3),
    honest: c.map(x => x.crit.honest ? 1 : 0).join(''), maxZ_mm: +(mean(c, x => x.maxZ) * 1000).toFixed(1),
    maxZ_cells_mm: c.map(x => Math.round(x.maxZ * 1000)).join('/'), maxX_mm: +(mean(c, x => x.maxX) * 1000).toFixed(1),
    maxAbsDY_mm: +(mean(c, x => x.maxAbsDY) * 1000).toFixed(1), upFrac: +mean(c, x => x.upFrac).toFixed(2), maxTq: +Math.max(...c.map(x => x.maxTq)).toFixed(4) };
  out.rows.push(row); console.log(JSON.stringify(row)); fs.writeFileSync(`${S}/exp/B2_results.json`, JSON.stringify(out, null, 2));
}
console.log('DONE B2');
