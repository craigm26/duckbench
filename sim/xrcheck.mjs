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
r = run([[0, [hand('right', true, [0, 1, 0])]], [450, [hand('right', true, [0, 1, 0])]], [500, [hand('right', false, [0, 1, 0])]]]);
check(r.flatMap(f => f.events).length === 0 && r.every(f => f.stick[1] === 0), 'a half-second still pinch is a way out: no move, no drive, nothing fired');
r = run([[0, [hand('left', true, [0, 1, 0])]], [700, [hand('left', true, [0, 1, 0.005])]], [800, [hand('left', false, [0, 1, 0.005])]]]);
check(r.flatMap(f => f.events).join() === 'confirm' && r.every(f => Math.abs(f.stick[1]) < 0.12), 'a pinch held still for 0.6 s or more is "confirm", with either hand');
check(X.releaseKind(100, 0.01) === 'tap' && X.releaseKind(450, 0) === 'none' && X.releaseKind(700, 0) === 'hold' && X.releaseKind(100, 0.05) === 'drag', 'releaseKind: tap, none, hold, drag');
r = run([[0, [hand('right', true, [0, 1, 0])]], [200, [hand('right', true, [0, 1, -0.1])]], [300, []], [400, [hand('right', false, [0, 1, 0])]]]);
check(r[2].stick[1] === 0 && r.flatMap(f => f.events).length === 0, 'a hand that leaves view mid-drag stops the duck and fires nothing');
const pad = (axes, extra = {}) => ({ key: 'pad', handedness: 'right', hand: false, axes, selecting: false, squeezing: false, pos: [0, 1, 0], ...extra });
r = run([[0, [pad([0, 0, 0.2, -0.8])]]]);
check(r[0].from === 'stick' && near(r[0].stick[1], -0.8), 'controller thumbstick drives');
r = run([[0, [pad([0, 0, 0, 0])]], [16, [pad([0, 0, 0, 0], { squeezing: true })]], [32, [pad([0, 0, 0, 0], { squeezing: true })]]]);
check(r.flatMap(f => f.events).join() === 'confirm', 'squeeze (grip) is "confirm", once, not every frame it is held');
const ray = (o, d) => ({ o, d });
const rh = (selecting, r2) => ({ key: 'r', handedness: 'right', hand: true, axes: null, selecting, squeezing: false, pos: [0, 1, 0], ray: r2 });
r = run([[0, [rh(true, ray([0, 1.5, 0], [0, -1, -1]))]], [80, [rh(true, ray([0, 1.5, 0], [0.5, -1, -1]))]], [120, [rh(false, ray([0, 1.5, 0], [0.9, -1, -1]))]]]);
check(r[2].taps.length === 1 && r[2].taps[0].ev === 'do' && r[2].taps[0].ray.d[0] === 0, 'a tap reports the ray from when the pinch began, not where it drifted');
check(r[1].held.length === 1 && r[1].held[0].ray.d[0] === 0.5 && r[0].pointer.d[0] === 0, 'held pinches report their current ray; the right hand is the pointer');
r = run([[0, [{ key: 'tp', handedness: 'none', hand: false, axes: null, selecting: true, squeezing: false, pos: null }]],
         [100, [{ key: 'tp', handedness: 'none', hand: false, axes: null, selecting: false, squeezing: false, pos: null }]]]);
check(r.flatMap(f => f.events).join() === 'do', 'a transient pointer with no position can still tap "do"');

// ── selection and poses ─────────────────────────────────────────────────────
const NAMES = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle', 'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll', 'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle'];
const HOME = NAMES.map((_, k) => k / 100), LO = NAMES.map(() => -1), HI = NAMES.map(() => 1);
const pose = { format: 'duck-pose/1', id: 'P1', name: 'Wing up', angles: { neck_pitch: 0.7, left_knee: 3, mouth: 0 } };
const menu = X.buildMenu([{ id: 'sit', label: 'Sit' }, { id: 'step_up', label: 'Step up' }], [pose]);
const withModes = X.buildMenu([{ id: 'sit', label: 'Sit' }], [pose], [{ id: 'help', label: 'Controls help' }, { id: 'spot', label: 'Send to a spot' }]);
check(withModes.map(m => m.kind).join() === 'mode,mode,pose,move', 'with modes: modes first, then poses, then moves');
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

// ── play.mjs: pointing, safe area, captions, laser, race, hand pose, ghost, ball ──
const P = await import('../site/play.mjs');
check(near(P.forwardOf(yq(0))[2], -1) && near(P.forwardOf(yq(Math.PI / 2))[0], -1), 'forwardOf: identity looks down -z, a quarter turn left looks down -x');
const down = { x: Math.sin(-0.4 / 2), y: 0, z: 0, w: Math.cos(-0.4 / 2) };
check(near(P.pitchOf(down), -0.4, 1e-9), 'pitchOf reads a downward look as negative');
const rollR = { x: 0, y: 0, z: Math.sin(-0.3 / 2), w: Math.cos(-0.3 / 2) };
check(near(P.rollOf(rollR), 0.3, 1e-9), 'rollOf: tilting right is positive');
const hit = P.rayFloor([0, 1.6, 0], [0, -1, -1], 0);
check(hit && near(hit[0], 0) && near(hit[2], -1.6), 'a ray 45 degrees down from 1.6 m meets the floor 1.6 m ahead');
check(P.rayFloor([0, 1.6, 0], [0, 0.2, -1], 0) === null, 'a ray pointing up never meets the floor');
const origin = [0.3, 0, -0.8];
const sp = P.xrToSim([0.3, 0, -1.3], origin);
check(near(sp[0], 0) && near(sp[1], 0.5), 'room point 50 cm beyond the duck origin is sim +y (the sim maps -z to +y)');
const back = P.simToXr(sp, origin);
check(near(back[0], 0.3) && near(back[2], -1.3), 'simToXr undoes xrToSim');
// floor picking on the flat page: a camera above the origin looking straight down
const view = [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,-2,1];          // eye at z=+2 looking down -z (sim z up)
const f = 1 / Math.tan(0.35), proj = [f,0,0,0, 0,f,0,0, 0,0,-1.002,-1, 0,0,-0.02,0];
const vp = new Array(16).fill(0);
for (let c = 0; c < 4; c++) for (let r2 = 0; r2 < 4; r2++) for (let k = 0; k < 4; k++) vp[c*4+r2] += proj[k*4+r2] * view[c*4+k];
const inv = P.invert4(vp);
const mid = P.floorFromNdc(inv, 0, 0), edge = P.floorFromNdc(inv, 1, 0);
check(mid && near(mid[0], 0, 1e-6) && near(mid[1], 0, 1e-6) && edge && near(edge[0], 2 / f, 1e-6), 'flat-page picking: screen centre is under the camera, the right edge is 2 tan(fov/2) out');
const sq = [[0, 0], [1, 0], [1, 1], [0, 1]];
check(P.pointInPolygon([0.5, 0.5], sq) && !P.pointInPolygon([1.5, 0.5], sq), 'point in polygon');
const fw = { vx: 0.25, vyaw: 0 };
check(P.safeGate({ x: 0.5, y: 0.5, yaw: 0 }, fw, sq).blocked === null, 'safe area: walking in the middle is allowed');
let gte = P.safeGate({ x: 0.95, y: 0.5, yaw: 0 }, fw, sq);
check(gte.blocked === 'edge' && gte.cmd.vx === 0, 'safe area: walking at the edge stops the duck');
gte = P.safeGate({ x: 0.95, y: 0.5, yaw: 0 }, { vx: 0, vyaw: 1 }, sq);
check(gte.blocked === null && gte.cmd.vyaw === 1, 'safe area: turning at the edge is allowed');
check(P.safeGate({ x: 0.95, y: 0.5, yaw: Math.PI }, fw, sq).blocked === null, 'safe area: walking away from the edge is allowed');
check(P.safeGate({ x: 0.95, y: 0.5, yaw: Math.PI }, { vx: -0.2, vyaw: 0 }, sq).blocked === 'edge', 'safe area: backing over the edge is stopped too');
check(P.safeGate({ x: 1.5, y: 0.5, yaw: Math.PI }, fw, sq).blocked === null && P.safeGate({ x: 1.5, y: 0.5, yaw: 0 }, fw, sq).blocked === 'outside', 'safe area: outside, only heading back in is allowed');
check(P.safeGate({ x: 5, y: 5, yaw: 0 }, fw, [[0, 0], [1, 0]]).blocked === null, 'safe area: fewer than 3 corners is no area');
const up = [1, 0, 0, 0], tipped = [Math.cos(0.7), Math.sin(0.7), 0, 0];
check(near(P.tiltOf(up), 0) && near(P.tiltOf(tipped), 1.4, 1e-9), 'tiltOf: upright 0, a 1.4 rad roll is 1.4');
check(P.duckState({ height: 0.12, tilt: 1.3, cmd: fw }) === 'fallen' && P.duckState({ height: 0.07, tilt: 0.1, cmd: { vx: 0, vyaw: 0 } }) === 'sitting'
      && P.duckState({ height: 0.12, tilt: 0.05, cmd: fw }) === 'walking' && P.duckState({ height: 0.12, tilt: 0.05, cmd: fw, doing: 'Kick left' }) === 'doing',
      'duckState: fallen, sitting, walking, doing');
const caps = [['standing', 'sitting'], ['sitting', 'standing'], ['standing', 'fallen'], ['fallen', 'standing'], ['standing', 'walking'], ['walking', 'standing'], ['standing', 'doing'], ['doing', 'standing']]
  .map(([a, b]) => P.stateCaption(a, b, 'Kick left'));
check(caps.join('|') === 'The duck sat down.|The duck stood up.|The duck fell over. Press Reset (R) to stand it up.|The duck is up again.|The duck is walking.|The duck stopped.|The duck is doing: Kick left.|Done. The duck is standing.',
      'a caption for every change of state: ' + caps.length + ' transitions');
check(P.stateCaption('standing', 'standing') === null && P.stateCaption('doing', 'doing', 'x') === null, 'no caption when nothing changed');
let c2 = P.steerTo({ x: 0, y: 0, yaw: 0 }, [1, 0], legs);
check(c2.vx === legs.fwd && near(c2.vyaw, 0), 'laser: dot straight ahead, walk at full speed');
c2 = P.steerTo({ x: 0, y: 0, yaw: 0 }, [0, 1], legs);
check(c2.vx === 0 && c2.vyaw > 0, 'laser: dot to the left, turn left on the spot first');
check(P.steerTo({ x: 0, y: 0, yaw: 0 }, [0.05, 0], legs).vx === 0, 'laser: on the dot, stop');
const race = P.makeRace([[0, 0], [1, 0], [1, 1]]);
const said = [race.step([0.5, 0.5], 0), race.step([0, 0.05], 1000), race.step([0, 0], 1500), race.step([1, 0], 4000), race.step([1, 1], 7000), race.step([0.02, 0], 10000)];
check(said[0] === null && /clock is running/.test(said[1]) && said[2] === null && /Gate 2 done/.test(said[3]) && /Last gate/.test(said[4]) && /Lap 1: 9\.0 s, best so far/.test(said[5]),
      'race: start on gate 1, gates in order, lap time ' + (said[5] || ''));
check(race.lap === 1 && race.best === 9 && race.next === 1, 'race: lap counted, best kept, gate 2 next');
check(race.step([1, 1], 11000) === null, 'race: a gate out of order does not count');
const names14 = NAMES, home14 = NAMES.map(() => 0), lo14 = NAMES.map(() => -0.5), hi14 = NAMES.map(() => 0.5);
const hp = P.handPose({ yaw: 0.3, pitch: -0.2, lift: 0.05, roll: 2 }, names14, home14, lo14, hi14);
check(near(hp[7], 0.3) && near(hp[6], 0.2) && near(hp[5], 0.2) && hp[8] === 0.5 && hp[0] === 0 && hp[3] === 0,
      'hand pose: head turn, nod, neck lift from hand height, tilt clamped to travel; legs stay standing');
const pf = P.poseFile('Hand pose', hp, names14, [...names14, 'mouth'], [...home14, 0.1]);
check(pf.format === 'duck-pose/1' && pf.units === 'radians' && Object.keys(pf.angles).length === 15 && pf.angles.mouth === 0.1 && pf.angles.head_yaw === hp[7],
      'a kept hand pose is duck-pose/1 with all 15 joints, beak at rest');
check(P.freshName('Hand pose', ['Hand pose', 'hand pose 2']) === 'Hand pose 3', 'kept poses get a fresh name');
const from = { x: 0, y: 0, yaw: 0 };
const tWalk = P.ghostWalkTime(from, [0, 0.3]);
check(near(tWalk, (Math.PI / 2) / P.GHOST_TURN + 0.3 / P.GHOST_WALK), 'ghost plan: time is turn then walk');
const g0 = P.ghostWalkAt(from, [0, 0.3], 0.5), g1 = P.ghostWalkAt(from, [0, 0.3], tWalk + 1);
check(g0.x === 0 && g0.y === 0 && g0.yaw > 0 && near(g1.y, 0.3) && g1.walking === false, 'ghost plan: turns on the spot first, ends on the spot');
check(P.gaitPose(home14, names14, Math.PI / 2)[2] > 0 && P.gaitPose(home14, names14, 0).every(v => v === 0), 'ghost gait swings the hips');
const fr = P.inFront({ x: 0, y: 0, yaw: Math.PI / 2 }, 0.2);
check(near(fr[0], 0) && near(fr[1], 0.2), 'ball: in front of the duck');
check(P.kickSide({ x: 0, y: 0, yaw: 0 }, [0.15, 0.05]) === 'kick_left' && P.kickSide({ x: 0, y: 0, yaw: 0 }, [0.15, -0.05]) === 'kick_right', 'ball: kick with the foot on the ball\'s side');
const kb = P.kickBallSpot({ x: 1, y: 1, yaw: Math.PI / 2 }, 1);
check(near(kb[0], 1 - P.KICK_SPOT.side) && near(kb[1], 1 + P.KICK_SPOT.fwd), 'ball: Drop spot is ahead of the left foot, in the duck\'s frame');
check(P.kickReady({ x: 1, y: 1, yaw: Math.PI / 2 }, kb).ok && !P.kickReady({ x: 0, y: 0, yaw: 0 }, [0.16, 0]).ok && !P.kickReady({ x: 0, y: 0, yaw: 0 }, [0.11, 0]).ok,
      'ball: in reach at the measured spot; 16 cm ahead or dead centre is out of reach');
const lu = P.kickLineUp({ x: 0, y: 0, yaw: 0 }, [0.5, 0.5], -1);
check(P.kickReady(lu, [0.5, 0.5]).ok && P.kickSide(lu, [0.5, 0.5]) === 'kick_right', 'ball: the line-up pose puts the ball in reach of the chosen foot');
check(P.MODES.length === 9 && P.MODES[0].id === 'help' && P.MODES.some(m => m.id === 'talk') && P.MODES.every(m => !/\u2014/.test(m.flat)), 'nine modes (talk included), help first, no em-dashes in their copy');
check(P.confirmLabel('plan', { planned: true }) === 'Go' && P.confirmLabel('plan', {}) === null && P.confirmLabel('safe', { closed: true }) === null && P.confirmLabel('race', {}) === 'Start', 'confirm button labels per mode');
check(P.cheatSheet(true).length === 5 && /Hold a pinch/.test(P.cheatSheet(true).join(' ')) && /Grip/.test(P.cheatSheet(false).join(' ')), 'cheat sheet for hands and for controllers');
check(P.path([[0, 0], [1, 0], [1, 1]], true).length === 3 && P.ring([0, 0], 0.1, 8).length === 8, 'marker geometry');

console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
