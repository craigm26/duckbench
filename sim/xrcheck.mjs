// The headset's input rules, without a headset.
//
//   node sim/xrcheck.mjs
//
// Everything in site/xrinput.mjs is a plain function of plain numbers, so this
// feeds it the frames a controller or a tracked hand would produce and checks
// what comes out: the drive command, the taps, the selection, the pose track
// and the caption text. It does not start WebXR, draw anything, or prove the
// browser fires select events the way the spec says; that needs a headset.
// Exit 1 on any failure.
import * as X from '../site/xrinput.mjs';
import { speeds } from '../site/intents.js';

const fail = [];
const check = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) fail.push(what); };
const near = (a, b, e = 1e-9) => Math.abs(a - b) < e;
const legs = speeds('legs'), skates = speeds('rollers');

// ── the stick mapping is the on-screen stick's, exactly ─────────────────────
// The mapping sim.js used inline before it moved to xrinput.mjs, kept here as
// the reference so the move cannot have changed it.
const before = (x, y, s) => Math.hypot(x, y) < 0.12 ? { vx: 0, vyaw: 0 }
  : { vx: -y > 0 ? -y * s.fwd : -y * -s.back, vyaw: -x * s.ang };
let same = true;
for (const s of [legs, skates])
  for (let x = -1; x <= 1.0001; x += 0.05) for (let y = -1; y <= 1.0001; y += 0.05) {
    const a = X.stickToCommand(x, y, s), b = before(x, y, s);
    if (!near(a.vx, b.vx) || !near(a.vyaw, b.vyaw)) same = false;
  }
check(same, 'stickToCommand matches the on-screen stick on a 41x41 grid, legs and skates');
check(near(X.stickToCommand(0, -1, legs).vx, legs.fwd), `stick full up walks forward at ${legs.fwd} m/s`);
check(near(X.stickToCommand(0, 1, legs).vx, legs.back), `stick full down walks back at ${legs.back} m/s`);
check(X.stickToCommand(-1, 0, legs).vyaw > 0 && X.stickToCommand(1, 0, legs).vyaw < 0, 'stick left turns left (positive yaw), right turns right');
check(X.stickToCommand(0.05, 0.08, legs).vx === 0, 'a resting thumb inside the dead band does nothing');

// ── which axes are the thumbstick ───────────────────────────────────────────
check(JSON.stringify(X.thumbstickOf([0, 0, 0.4, -0.9])) === '[0.4,-0.9]', 'xr-standard: thumbstick on axes 2 and 3');
check(JSON.stringify(X.thumbstickOf([0.3, -0.7])) === '[0.3,-0.7]', 'two-axis pad: thumbstick on axes 0 and 1');
check(JSON.stringify(X.thumbstickOf(null)) === '[0,0]', 'a hand with no gamepad has no stick');

// ── heading and pinch-drag ──────────────────────────────────────────────────
const yq = a => ({ x: 0, y: Math.sin(a / 2), z: 0, w: Math.cos(a / 2) });
check(near(X.yawOf(yq(0)), 0) && near(X.yawOf(yq(0.7)), 0.7) && near(X.yawOf(yq(-2)), -2), 'yawOf reads a pure heading back');
const tilt = { x: Math.sin(0.3 / 2), y: 0, z: 0, w: Math.cos(0.3 / 2) };
check(near(X.yawOf(tilt), 0), 'looking down at the duck does not change the heading');
let s = X.pinchToStick([0, 1, -0.3], [0, 1, -0.45], 0);
check(near(s[0], 0) && near(s[1], -1), 'facing -z, hand 15 cm forward is stick full up');
s = X.pinchToStick([0, 1, 0], [0.075, 1, 0], 0);
check(near(s[0], 0.5) && near(s[1], 0), 'facing -z, hand 7.5 cm right is stick half right');
s = X.pinchToStick([0, 1, 0], [-0.15, 1, 0], Math.PI / 2);
check(near(s[0], 0, 1e-9) && near(s[1], -1, 1e-9), 'turned to face -x, hand toward -x is forward, not left');
s = X.pinchToStick([0, 1, 0], [0, 1.3, 0], 0);
check(near(s[0], 0) && near(s[1], 0), 'lifting the hand does nothing');
s = X.pinchToStick([0, 0, 0], [0.5, 0, -0.5], 0);
check(near(Math.hypot(...s), 1), 'a long reach is clamped to full stick');

// ── the per-frame state machine ─────────────────────────────────────────────
const hand = (handedness, selecting, pos) => ({ key: handedness, handedness, hand: true, axes: null, selecting, squeezing: false, pos });
function run(frames) {
  const inp = X.makeXRInput();
  const out = [];
  frames.forEach(([t, srcs, yaw]) => out.push(inp.update(srcs, { now: t, headYaw: yaw || 0 })));
  return out;
}
let r = run([[0, [hand('right', false, [0, 1, -0.3])]], [10, [hand('right', true, [0, 1, -0.3])]],
             [120, [hand('right', true, [0.005, 1, -0.3])]], [200, [hand('right', false, [0.005, 1, -0.3])]]]);
check(r.flatMap(f => f.events).join() === 'do' && r.every(f => f.stick[0] === 0 && f.stick[1] === 0), 'a quick right pinch is one "do" and never drives');
r = run([[0, [hand('left', true, [0, 1, 0])]], [100, [hand('left', false, [0, 1, 0])]]]);
check(r.flatMap(f => f.events).join() === 'next', 'a quick left pinch selects the next item');
r = run([[0, [hand('right', true, [0, 1, 0])]], [100, [hand('right', true, [0, 1, -0.1])]],
         [200, [hand('right', true, [0, 1, -0.15])]], [300, [hand('right', false, [0, 1, -0.15])]]]);
check(r[1].from === 'pinch' && r[1].stick[1] < -0.6 && r[2].stick[1] <= -0.99, 'pinch and push forward drives forward, growing with reach');
check(r.flatMap(f => f.events).length === 0, 'a pinch that drove does not also fire on release');
check(r[3].stick[1] === 0, 'releasing the pinch stops the duck');
r = run([[0, [hand('right', true, [0, 1, 0])]], [600, [hand('right', true, [0, 1, 0])]], [700, [hand('right', false, [0, 1, 0])]]]);
check(r.flatMap(f => f.events).length === 0 && r.every(f => f.stick[1] === 0), 'a long still pinch is a way out: no move, no drive');
r = run([[0, [hand('right', true, [0, 1, 0])]], [200, [hand('right', true, [0, 1, -0.1])]], [300, []], [400, [hand('right', false, [0, 1, 0])]]]);
check(r[2].stick[1] === 0 && r.flatMap(f => f.events).length === 0, 'a hand that leaves view mid-drag stops the duck and fires nothing');
const pad = (axes, extra = {}) => ({ key: 'pad', handedness: 'right', hand: false, axes, selecting: false, squeezing: false, pos: [0, 1, 0], ...extra });
r = run([[0, [pad([0, 0, 0.2, -0.8])]]]);
check(r[0].from === 'stick' && near(r[0].stick[1], -0.8), 'controller thumbstick drives');
r = run([[0, [pad([0, 0, 0, 0])]], [16, [pad([0, 0, 0, 0], { squeezing: true })]], [32, [pad([0, 0, 0, 0], { squeezing: true })]]]);
check(r.flatMap(f => f.events).join() === 'next', 'squeeze selects the next item once, not every frame it is held');
r = run([[0, [{ key: 'tp', handedness: 'none', hand: false, axes: null, selecting: true, squeezing: false, pos: null }]],
         [100, [{ key: 'tp', handedness: 'none', hand: false, axes: null, selecting: false, squeezing: false, pos: null }]]]);
check(r.flatMap(f => f.events).join() === 'do', 'a transient pointer with no position can still tap "do"');

// ── selection and poses ─────────────────────────────────────────────────────
const NAMES = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle', 'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll', 'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle'];
const HOME = NAMES.map((_, k) => k / 100), LO = NAMES.map(() => -1), HI = NAMES.map(() => 1);
const pose = { format: 'duck-pose/1', id: 'P1', name: 'Wing up', angles: { neck_pitch: 0.7, left_knee: 3, mouth: 0 } };
const menu = X.buildMenu([{ id: 'sit', label: 'Sit' }, { id: 'step_up', label: 'Step up' }], [pose]);
check(menu.length === 3 && menu[0].kind === 'pose' && menu[0].label === 'Wing up' && menu[1].kind === 'move', 'saved poses come first, then the moves');
check(X.nextIndex(2, 3) === 0 && X.nextIndex(0, 0) === 0, 'next wraps around, and an empty list stays at 0');
const q = X.poseToQ(pose, NAMES, HOME, LO, HI);
check(q.length === 14 && q[5] === 0.7 && q[3] === 1 && q[0] === HOME[0], 'pose to 14 joints: by name, clamped to travel, missing joints at home');
const tr = X.poseTrack(q, HOME);
check(tr.length === 3 && tr[0].t < tr[1].t && tr[1].t < tr[2].t && tr[2].pose.every((v, k) => v === HOME[k]), 'pose track goes there, holds, comes back to standing');

// ── caption text ────────────────────────────────────────────────────────────
check(X.describeDrive({ vx: 0.25, vyaw: -1 }) === 'walking forward, turning right' && X.describeDrive({ vx: 0, vyaw: 0 }) === null, 'drive in words');
let c = X.captionLines({ status: '', playing: null, driving: null, selected: 'Wing up (your pose)', hands: true });
check(c[0] === 'Duck is standing' && c[1] === 'Selected: Wing up (your pose)' && /Right pinch/.test(c[2]), 'idle caption: standing, selection, hand hints');
c = X.captionLines({ status: 'Step up: no step ahead. Walking there first.', playing: 'Step up', driving: null, selected: 'Step up', hands: false });
check(c[0].startsWith('Step up: no step') && /Trigger/.test(c[2]), 'the page status wins the first line; controller hints without hands');
check(X.wrap('Step up: no step ahead. Walking there first.', 26).every(l => l.length <= 26), 'wrap keeps every line inside the panel');
check(near(X.followYaw(0, 0.3), 0) && near(X.followYaw(0, 1.0), 0.5) && near(X.followYaw(0, -1.0), -0.5),
      'caption follows the head only past half a radian');
check(near(X.followYaw(3.0, -3.0), 3.0), 'caption follow takes the short way round past +-pi (0.28 rad, inside the slack)');

console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
