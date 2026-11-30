# Variant: a 40 mm neck link (the stock robot has 50 mm)

**A change to the robot, measured in simulation on 2026-09-07. It is not an entry on the
leaderboard — the leaderboard is one plant (`scene.mjb`, digest `3f8c9ab9b409…`) and this is a
different one.**

## What was changed

One number in `sim/scene_physics.xml`: the `neck_pitch` body's position inside the `neck` body,
`pos="0 -0.05 -0"` → `pos="0 -0.04 -0"`. That is the centre distance between the `neck_pitch`
joint axis and the `head_pitch` joint axis, 50 mm on the stock robot, 40 mm here. Nothing else
moves: head, jaw, masses, servos, gains, limits and the staircase are the stock ones.
`compile_neck.mjs` (run from `sim/`) compiles the variant plants; compiling the unchanged XML
reproduces the shipped `scene.mjb` byte for byte (digest `3f8c9ab9b409ba74…`), so the variants
differ only in that link. This plant's digest: `8c94204ef6ea1599e16b97e8d261e96a89f29c8a2d5768e5cf0142a2838f0bc4`.

## What was measured

1. **The round-6 torque trace** (`climb/r6_limits.mjs`, unchanged but for paths; parity with the
   scorer 9/9 EXACT on every plant): the `neck_pitch` horizontal lever during the push-off shrinks
   from 12–89 mm (stock) to 12–78 mm, so the servo's 0.6405 N·m is worth 8.2 N at the beak instead
   of 7.2 N, against a 7.23 N body. `results/limits_stock_vaults_on_neck50.json` and
   `…_on_neck40.json` trace the two best stock vaults on each plant.
2. **The stock vaults do not survive the change**: on any shorter neck the published moves fall
   from a 5-of-9 ceiling to 0 or 1 — they were tuned for a 50 mm reach.
3. **So the round-6 ceiling search was re-run on every plant** (`climb/r6_ceiling_search.mjs`,
   unchanged but for paths; equal 1500 s wall-clock budgets, four searches sharing one Raspberry
   Pi 5, warm-started from the stock vault): stock 50 mm → ceilingCore **5** (its warm-start incumbent — the search found nothing
   better in the budget), 45 → 4, **40 → 6**, 35 → 5, 30 → 5, 20 → 3 (`results/round1/`, `results/other_necks/`). The 40 mm and 30 mm plants
   were then continued solo for another 1500 s from their own bests (`results/r6_ceiling-results.json`
   here is the 40 mm continuation): 40 mm reached ceilingCore **6 of 9 with kCore 5, kCoreStable 5**
   (move `f6d989d344a1`, `intents/best_neck40_r6_ceilvault_60mm.json`); 30 mm did not improve.
4. **The trace on that move** (`results/limits_neck40_best.json`, parity 9/9): the neck servo is at
   its torque ceiling in 1 % of push-off ticks, the hips 38 %, the knees 30 %. Its three misses are
   two of the three 70 mm cells and the slippery high-drop cell at 50 mm.

## What it does and does not say

- A 10 mm shorter neck is the first change to the robot that has moved the ceiling past 5 of 9 in
  this harness. 6 is still short of the bar of 7, after roughly 1,000 evaluations on that plant.
- On the STOCK plant the neck servo is at its cap for only 4–9 % of push-off ticks while the hips
  are at 45 % and the knees 31–43 % (`limits_stock_vaults_on_neck50.json` →
  `files[].summary.meanTorqueCeilingFrac_pushOff`). The published "the strut is the limit"
  reading is lever geometry, not observed neck saturation; the shorter neck helps by relieving the
  whole push-off (any actuator at its cap: 67–73 % of push-off ticks → 45–57 %).
- Simulation only. Nothing here has run on hardware, and this plant is an approximate body.
- Which printed part sets the 50 mm is NOT identified here. The number is the joint-to-joint
  distance in Pollen's model; `sim/assets/neck.stl` and `neck_pitch.stl` are the collision
  meshes near it, not a CAD drawing. Check Pollen's CAD before cutting anything.

## Reproduce

```bash
cd duckbench/sim && npm ci
S=/some/dir NECKS=40 node ../challenge/variants/neck40/compile_neck.mjs     # writes $S/plant_neck40/scene.mjb
cd $S/plant_neck40 && node /path/to/duckbench/climb/robust.mjs                # parity phase on the variant plant
# then score the intent from that cwd with scoreRobust, or run r6_ceiling_search.mjs with P/PIN pointed at climb/
```
