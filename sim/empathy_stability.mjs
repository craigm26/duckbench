// empathy_stability.mjs — 50-transition MuJoCo physics check for speech-reactive
// Microduck emotions (empathy-layer.md sections 5 & 7).
//
// Loads all 13 upstream `robotd/emotions/*.json` keyframe timelines, plays them
// through the real 50 Hz standing policy (`BEST_alpha_stand.onnx`) inside
// `ac_scene.mjb` with the full BAM m6 friction + actuation-delay plant
// (`ac_plant.mjs`), and tests:
//   1. Every individual emotion played to completion.
//   2. 50 mid-pose emotion interruptions (emotion A cut at 35–75% straight into
//      emotion B), comparing HARD CUT (instant snap to new command) against
//      SMOOTH BLEND (0.6 s minimum-jerk blend between interrupted pose and next).
//
// Run from duckbench/sim/:
//   node empathy_stability.mjs --emotions /home/craigm26/src/upstream/microduck/robotd/emotions
import load from 'mujoco';
import * as ort from 'onnxruntime-node';
import fs from 'node:fs';
import path from 'node:path';
import { declaredDefaultPose } from './onnx_meta.mjs';
import { makePlant } from './ac_plant.mjs';
import { makeLoop } from '../site/duckloop.mjs';

const args = process.argv.slice(2);
const emoIdx = args.indexOf('--emotions');
const EMO_DIR = emoIdx >= 0 ? args[emoIdx + 1] : '/home/craigm26/src/upstream/microduck/robotd/emotions';
const OUT_IDX = args.indexOf('--out');
const OUT_FILE = OUT_IDX >= 0 ? args[OUT_IDX + 1] : null;
const POLICY_FILE = args.includes('--walk') ? 'alpha_walking.onnx' : 'BEST_alpha_stand.onnx';

const C = JSON.parse(fs.readFileSync('duckkit-constants.json', 'utf8'));
const { HOME, LO, HI, buildObs, projectedGravity, command, findDuckJoints } = makeLoop(C);

// Load all upstream emotion JSONs (excluding any with "skill": "sit" from standing-only interruption counts,
// while still reporting them explicitly in the solo pass).
const emotions = new Map();
for (const f of fs.readdirSync(EMO_DIR).sort()) {
  if (!f.endsWith('.json')) continue;
  const name = f.replace(/\.json$/, '');
  const raw = JSON.parse(fs.readFileSync(path.join(EMO_DIR, f), 'utf8'));
  const kfs = raw.keyframes ?? [];
  const duration = kfs.length ? kfs[kfs.length - 1].t : 0;
  const hasSit = kfs.some(k => k.skill === 'sit');
  emotions.set(name, { name, keyframes: kfs, duration, hasSit });
}

function sampleEmotion(emo, t) {
  const kfs = emo.keyframes;
  if (!kfs.length || t <= kfs[0].t) return frameOf(kfs[0] ?? {});
  if (t >= kfs[kfs.length - 1].t) return frameOf(kfs[kfs.length - 1]);
  for (let i = 0; i < kfs.length - 1; i++) {
    const a = kfs[i], b = kfs[i + 1];
    if (t >= a.t && t <= b.t) {
      const u = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
      const fa = frameOf(a), fb = frameOf(b);
      return lerpFrame(fa, fb, u);
    }
  }
  return frameOf(kfs[kfs.length - 1]);
}

function frameOf(k) {
  return {
    head: [k.neck ?? 0, k.head_pitch ?? 0, k.head_yaw ?? 0, k.head_roll ?? 0],
    bodyZ: k.body_z ?? 0,
    bodyPitch: k.body_pitch ?? 0,
  };
}

function minJerk(u) {
  const c = Math.min(1, Math.max(0, u));
  return c * c * c * (10 + c * (-15 + 6 * c));
}

function lerpFrame(a, b, u) {
  return {
    head: [0, 1, 2, 3].map(i => a.head[i] + (b.head[i] - a.head[i]) * u),
    bodyZ: a.bodyZ + (b.bodyZ - a.bodyZ) * u,
    bodyPitch: a.bodyPitch + (b.bodyPitch - a.bodyPitch) * u,
  };
}

const NEUTRAL = { head: [0, 0, 0, 0], bodyZ: 0, bodyPitch: 0 };

const mj = await load();
mj.FS.writeFile('/s.mjb', new Uint8Array(fs.readFileSync('ac_scene.mjb')));
const model = mj.MjModel.mj_loadBinary('/s.mjb', new mj.MjVFS());
const data = new mj.MjData(model);
const D = findDuckJoints(model);

let GYRO = -1;
for (let i = 0; i < model.nsensor; i++) {
  if (model.sensor(i).name === 'imu_ang_vel') GYRO = model.sensor(i).adr;
}
if (GYRO < 0) throw new Error('imu_ang_vel sensor missing');

const session = await ort.InferenceSession.create('./' + POLICY_FILE);
const reference = declaredDefaultPose('./' + POLICY_FILE, HOME) ?? HOME;
const plant = makePlant(mj, model, data, D, 0x51ed270b);

const quat = () => [
  data.qpos[D.freeQpos + 3],
  data.qpos[D.freeQpos + 4],
  data.qpos[D.freeQpos + 5],
  data.qpos[D.freeQpos + 6],
];

function resetDuck() {
  mj.mj_resetData(model, data);
  data.qpos[D.freeQpos + 2] = 0.125;
  data.qpos[D.freeQpos + 3] = 1;
  for (let k = 0; k < 14; k++) {
    data.qpos[D.qpos[k]] = HOME[k];
    data.ctrl[k] = HOME[k];
  }
  mj.mj_forward(model, data);
  plant.resetDelay(HOME);
}

async function stepTick(lastAction, frame) {
  const jp = [], jv = [];
  for (let k = 0; k < 14; k++) {
    jp.push(data.qpos[D.qpos[k]]);
    jv.push(data.qvel[D.dof[k]]);
  }
  const gyro = [data.sensordata[GYRO], data.sensordata[GYRO + 1], data.sensordata[GYRO + 2]];
  const g = projectedGravity(quat());
  const cmd = command({
    vx: 0, vy: 0, vyaw: 0,
    head: frame.head,
    bodyZ: frame.bodyZ,
    bodyRoll: 0,
    bodyPitch: frame.bodyPitch,
  });
  const obs = buildObs(gyro, g, jp, jv, lastAction, cmd, reference);
  const out = await session.run({ obs: new ort.Tensor('float32', obs, [1, 61]) });
  const action = Array.from(out.actions.data);
  const ctrl = new Array(14);
  for (let k = 0; k < 14; k++) {
    ctrl[k] = Math.min(Math.max(reference[k] + action[k], LO[k]), HI[k]);
  }
  plant.stepTick(ctrl);
  const gAfter = projectedGravity(quat());
  const z = data.qpos[D.freeQpos + 2];
  const tiltDeg = Math.acos(Math.min(1, Math.max(-1, -gAfter[2]))) * (180 / Math.PI);
  const gyroMag = Math.hypot(gyro[0], gyro[1], gyro[2]);
  const fell = z < 0.085 || gAfter[2] > -0.75;
  return { action, z, tiltDeg, gyroMag, fell };
}

// 1. Solo playback of all 13 emotions
const soloResults = [];
for (const emo of emotions.values()) {
  resetDuck();
  let lastAction = new Array(14).fill(0);
  // 1.0 s settle at neutral
  for (let t = 0; t < 50; t++) ({ action: lastAction } = await stepTick(lastAction, NEUTRAL));

  let fell = false, maxTilt = 0, minZ = 1, maxGyro = 0;
  const totalTicks = Math.ceil((emo.duration + 1.0) * 50);
  for (let i = 0; i < totalTicks; i++) {
    const tSec = i / 50;
    const frame = tSec <= emo.duration ? sampleEmotion(emo, tSec) : NEUTRAL;
    const r = await stepTick(lastAction, frame);
    lastAction = r.action;
    if (r.fell) fell = true;
    if (r.tiltDeg > maxTilt) maxTilt = r.tiltDeg;
    if (r.z < minZ) minZ = r.z;
    if (r.gyroMag > maxGyro) maxGyro = r.gyroMag;
  }
  soloResults.push({
    emotion: emo.name,
    duration_s: Number(emo.duration.toFixed(2)),
    has_sit: emo.hasSit,
    fell,
    max_tilt_deg: Number(maxTilt.toFixed(1)),
    min_z_mm: Number((minZ * 1000).toFixed(1)),
    max_gyro_rads: Number(maxGyro.toFixed(2)),
  });
}

// 2. 50 mid-pose emotion interruptions: hard-cut vs 0.6s minimum-jerk blend
function lcg(seed) {
  let s = seed >>> 0;
  return () => ((s = (1664525 * s + 1013904223) >>> 0) / 2 ** 32);
}

const standingNames = [...emotions.keys()].filter(k => !emotions.get(k).hasSit);
const rng = lcg(20261204);
const transitions = [];
for (let i = 0; i < 50; i++) {
  const a = standingNames[Math.floor(rng() * standingNames.length)];
  let b = standingNames[Math.floor(rng() * standingNames.length)];
  if (b === a) b = standingNames[(standingNames.indexOf(a) + 1) % standingNames.length];
  const cutFrac = 0.35 + 0.40 * rng(); // cut A between 35% and 75%
  transitions.push({ a, b, cutFrac });
}

async function runInterruptions(blendSeconds) {
  resetDuck();
  let lastAction = new Array(14).fill(0);
  for (let t = 0; t < 50; t++) ({ action: lastAction } = await stepTick(lastAction, NEUTRAL));

  let falls = 0;
  let globalMaxTilt = 0;
  let globalMinZ = 1;
  let transitionPeakGyros = [];
  let failedTransitions = [];
  let prevFrame = NEUTRAL;

  for (let idx = 0; idx < transitions.length; idx++) {
    const { a, b, cutFrac } = transitions[idx];
    const emoA = emotions.get(a);
    const emoB = emotions.get(b);
    const cutTime = Math.max(0.25, emoA.duration * cutFrac);
    const ticksA = Math.ceil(cutTime * 50);
    const ticksB = Math.ceil(Math.min(emoB.duration, 1.4) * 50);

    // Play A up to cut point (blending from prevFrame if blendSeconds > 0)
    const startFrameA = prevFrame;
    let fellHere = false;
    for (let i = 0; i < ticksA; i++) {
      const tSec = i / 50;
      let target = sampleEmotion(emoA, tSec);
      if (blendSeconds > 0 && tSec < blendSeconds) {
        target = lerpFrame(startFrameA, target, minJerk(tSec / blendSeconds));
      }
      prevFrame = target;
      const r = await stepTick(lastAction, target);
      lastAction = r.action;
      if (r.tiltDeg > globalMaxTilt) globalMaxTilt = r.tiltDeg;
      if (r.z < globalMinZ) globalMinZ = r.z;
      if (r.fell) fellHere = true;
    }

    // Interrupt immediately into B (measure peak gyro during first 0.5 s of interruption)
    const cutFrame = prevFrame;
    let peakGyroAtCut = 0;
    for (let i = 0; i < ticksB; i++) {
      const tSec = i / 50;
      let target = sampleEmotion(emoB, tSec);
      if (blendSeconds > 0 && tSec < blendSeconds) {
        target = lerpFrame(cutFrame, target, minJerk(tSec / blendSeconds));
      }
      prevFrame = target;
      const r = await stepTick(lastAction, target);
      lastAction = r.action;
      if (i < 25 && r.gyroMag > peakGyroAtCut) peakGyroAtCut = r.gyroMag;
      if (r.tiltDeg > globalMaxTilt) globalMaxTilt = r.tiltDeg;
      if (r.z < globalMinZ) globalMinZ = r.z;
      if (r.fell) fellHere = true;
    }
    transitionPeakGyros.push(peakGyroAtCut);

    if (fellHere) {
      falls++;
      failedTransitions.push({ idx, a, b, cutFrac: Number(cutFrac.toFixed(2)) });
      // Reset so remaining transitions are still measured independently
      resetDuck();
      lastAction = new Array(14).fill(0);
      prevFrame = NEUTRAL;
      for (let t = 0; t < 50; t++) ({ action: lastAction } = await stepTick(lastAction, NEUTRAL));
    }
  }

  transitionPeakGyros.sort((x, y) => x - y);
  const p50Gyro = transitionPeakGyros[Math.floor(transitionPeakGyros.length * 0.5)];
  const p95Gyro = transitionPeakGyros[Math.floor(transitionPeakGyros.length * 0.95)];
  return {
    blend_seconds: blendSeconds,
    transitions: transitions.length,
    falls,
    pass_rate: Number(((transitions.length - falls) / transitions.length).toFixed(4)),
    max_tilt_deg: Number(globalMaxTilt.toFixed(1)),
    min_z_mm: Number((globalMinZ * 1000).toFixed(1)),
    cut_gyro_p50_rads: Number(p50Gyro.toFixed(2)),
    cut_gyro_p95_rads: Number(p95Gyro.toFixed(2)),
    failed_transitions: failedTransitions,
  };
}

const hardCut = await runInterruptions(0.0);
const smoothBlend = await runInterruptions(0.6);

const report = {
  date: new Date().toISOString().slice(0, 10),
  policy: POLICY_FILE,
  plant: 'ac_scene.mjb + ac_plant.mjs (BAM m6 friction + 15-30ms delay)',
  emotions_dir: EMO_DIR,
  emotion_count: emotions.size,
  solo: soloResults,
  interruptions_hard_cut: hardCut,
  interruptions_smooth_blend: smoothBlend,
};

console.log(`Policy: ${POLICY_FILE} | Emotions: ${emotions.size}`);
console.log(`Solo playback: ${soloResults.filter(r => !r.fell).length}/${soloResults.length} standing`);
for (const r of soloResults) {
  console.log(`  ${r.emotion.padEnd(11)} dur=${r.duration_s.toFixed(2)}s  fell=${String(r.fell).padEnd(5)} max_tilt=${r.max_tilt_deg.toFixed(1)}deg  min_z=${r.min_z_mm.toFixed(1)}mm  max_gyro=${r.max_gyro_rads.toFixed(2)}rad/s`);
}
console.log(`\n50 mid-pose interruptions:`);
console.log(`  hard_cut     (0.0s): falls=${hardCut.falls}/50  max_tilt=${hardCut.max_tilt_deg}deg  min_z=${hardCut.min_z_mm}mm  cut_gyro p50=${hardCut.cut_gyro_p50_rads} p95=${hardCut.cut_gyro_p95_rads} rad/s`);
console.log(`  smooth_blend (0.6s): falls=${smoothBlend.falls}/50  max_tilt=${smoothBlend.max_tilt_deg}deg  min_z=${smoothBlend.min_z_mm}mm  cut_gyro p50=${smoothBlend.cut_gyro_p50_rads} p95=${smoothBlend.cut_gyro_p95_rads} rad/s`);

if (OUT_FILE) {
  fs.mkdirSync(path.dirname(OUT_FILE), { recursive: true });
  fs.writeFileSync(OUT_FILE, JSON.stringify(report, null, 2) + '\n');
  console.log(`\nWrote ${OUT_FILE}`);
}
