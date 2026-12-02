# 2026-09-06 — wall as guide, momentum, chimney (three cheap experiments, all negative)

Scripts run from `sim/` with `S=<dir>` (they import `../climb/robust.mjs` by absolute path;
a `node_modules` symlink to `sim/node_modules` is needed next to them).

- `wallguide.mjs` → `A_results.json`: the three best 60 mm vaults re-scored on the 9-cell core
  grid with the spawn slid toward the north wall (face at STAIR_Y + 0.145; duck half-width 85 mm,
  so side ≥ 0.06 touches). Clears fall monotonically with side; 0 of 9 from side 0.04–0.06 on.
  ±1 control tick (20 ms) probes at the file's own side: 5/5 → 1/1 and 3/3.
- `momentum.mjs`, `momentum2.mjs` → `B_results.json`, `B2_results.json`: forward velocity
  0–2 m/s injected at spawn (B: settleTicks 0, which alone drops the vault to 0/9; B2: from the
  rig's own handoff state of a settled HOME hold). Trunk peak 122–133 mm mean at every vx; no trend.
- `chimney*.mjs` → `C*_results*.json`: a 50 kg slab facing the north wall, duck splayed between
  them. C (harness episode) was invalid: unlaid step bodies sat on the duck (call clearStairs).
  C2/C3 direct loops: both-face contact ≤ 1 of 150 ticks in every row (gaps 110–230 mm, crouched/
  half/straight legs, hip-roll target 1.2 rad past the stop so the servo sits at 0.64 N·m), and
  three positive controls (torque ×3 + friction 3; stop widened to 0.8 rad; both) never hung
  either — the instrument never registered a hang, so it separates nothing beyond: the hip-roll
  stop is 0.384 rad, kp is 0.55 N·m/rad (a keyframe clamped to the joint range squeezes ≤ 0.1 N·m),
  and a static splayed pose does not self-centre between two faces.

## Neck lever (2026-09-07) — `neck_lever/`

Plants compiled from scene_physics.xml with the `neck_pitch` link (stock 50 mm) at 45/40/35/30/20 mm
(`compile_neck.mjs`; the stock recompile reproduces scene.mjb's digest 3f8c9ab9b409ba74). `limits_neck.mjs`
is r6_limits.mjs with absolute paths (parity 9/9 EXACT on every plant); `ceiling_neck.mjs` is
r6_ceiling_search.mjs writing into the plant dir. Round 1: 50/40/30/20 mm, 1500 s each, four in parallel,
warm-started from the stock vault → ceilingCore 4 / 6 / 5 / 3. Round 2: 45 and 35 mm fresh (4, 5), 40 and
30 mm continued solo from their own bests (40 mm: ceiling 6, kCore 5 stable 5, move f6d989d344a1;
30 mm: no gain). Lever during push-off shrinks 89 → 78 mm (40 mm neck), neck force at the beak
7.17 → 8.2 N; on the 40 mm best the neck is at its cap 2 % of push-off ticks, hips 28 %, knees 16 %.
7 of 9 was NOT reached: the curve peaks at 40 mm with 6.
