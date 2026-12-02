// Play modes for the practice duck: the rules, with no DOM, no WebGL and no
// WebXR objects in them, so sim/xrcheck.mjs can run every one in node.
//
// Coordinates: "sim" points are MuJoCo floor coordinates [x, y] in metres,
// z up. "xr" points are WebXR reference-space [x, y, z], y up. The page puts
// the sim origin at `origin` in the room (see render.js placeM), which maps
// sim (x, y, z) to xr (x + ox, z + oy, -y + oz).

const wrapA = a => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);

// ── the modes ──────────────────────────────────────────────────────────────
// `do` is the main action (right pinch, right trigger, or a click on the
// floor). `confirm` is the second one (grip, a still pinch held for a moment,
// or the Confirm button on the page).
export const MODES = [
  { id: 'help',     label: 'Controls help',
    flat: 'Pick a mode, then click the floor in the picture.',
    do: null, confirm: null },
  { id: 'spot',     label: 'Send to a spot',
    flat: 'Click a spot on the floor. The duck walks there.',
    do: 'send the duck to the spot you point at', confirm: null },
  { id: 'plan',     label: 'Plan, then Go',
    flat: 'Click the floor to plan a walk, or ghost the Studio motion. A see-through duck shows the plan. Press Go to run it.',
    do: 'plan a walk to the spot you point at', confirm: 'Go: run the plan' },
  { id: 'posehand', label: 'Pose with your hands',
    flat: 'Drag in the picture to turn and nod the ghost head. Shift-drag to lift the neck and tilt. Keep saves it as a pose.',
    do: 'keep the ghost pose in your poses', confirm: null },
  { id: 'safe',     label: 'Safe area',
    flat: 'Click three or more corners on the floor, then Close. The duck stops at the edge.',
    do: 'add a corner where you point', confirm: 'close the area (3 corners or more)' },
  { id: 'laser',    label: 'Laser pointer',
    flat: 'Hold the mouse button down on the floor. The duck chases the dot.',
    do: 'hold to make the duck chase the dot', confirm: null },
  { id: 'ball',     label: 'Ball',
    flat: 'Click the floor to put the ball there, or press Drop to put it in front of the left foot. Kick walks up to it if it has to, then kicks.',
    do: 'put the ball where you point', confirm: 'kick (walks up to it first)' },
  { id: 'talk',     label: 'Talk to the duck',
    flat: 'Type or say a sentence. If it has a clear feeling in it, the duck reacts with its head after a 3 second countdown you can cancel.',
    do: 'listen for one sentence', confirm: 'cancel a reaction' },
  { id: 'race',     label: 'Race track',
    flat: 'Click three or more gates in order, then Start. Drive through every gate and back to the first for a lap.',
    do: 'add a gate where you point', confirm: 'start the race (3 gates or more)' },
];
export const modeById = id => MODES.find(m => m.id === id) || null;

/** The page's Confirm button label, per mode, or null to hide it. */
export function confirmLabel(mode, st = {}) {
  switch (mode) {
    case 'plan': return st.planned ? 'Go' : null;
    case 'posehand': return 'Keep';
    case 'safe': return st.closed ? null : 'Close';
    case 'ball': return 'Kick';
    case 'race': return st.closed ? null : 'Start';
    case 'talk': return st.pending ? 'Cancel' : null;
    default: return null;
  }
}

/** The whole cheat sheet, as caption lines for the headset. */
export function cheatSheet(hands) {
  return hands ? [
    'Controls (hands)',
    'Left pinch: next mode or item. Right pinch: do it.',
    'Pinch and move your hand: walk and turn.',
    'Hold a pinch still for a second: confirm (Go, Close, Kick, Start).',
    'Point with your right hand. Exit with the headset\'s own button.',
  ] : [
    'Controls (controllers)',
    'Left trigger: next mode or item. Right trigger: do it.',
    'Thumbstick: walk and turn. Grip: confirm (Go, Close, Kick, Start).',
    'Point with the right controller at the floor.',
    'Exit with the headset\'s own button.',
  ];
}

/** Hint line for the headset caption, per mode. */
export function xrHint(mode, hands) {
  const m = modeById(mode);
  const R = hands ? 'Right pinch' : 'Right trigger', C = hands ? 'Hold pinch' : 'Grip';
  if (!m || !m.do) return hands
    ? 'Right pinch: do it. Left pinch: next. Pinch and move: walk.'
    : 'Trigger: do it. Grip: confirm. Stick: walk.';
  return `${R}: ${m.do}.` + (m.confirm ? ` ${C}: ${m.confirm}.` : '');
}

// ── pointing at the floor ──────────────────────────────────────────────────

/** WebXR quaternion {x,y,z,w} applied to (0,0,-1): where it looks. */
export function forwardOf(q) {
  return [-2 * (q.x * q.z + q.w * q.y), -2 * (q.y * q.z - q.w * q.x), -(1 - 2 * (q.x * q.x + q.y * q.y))];
}
/** Pitch of a WebXR quaternion, radians, positive looking up. */
export function pitchOf(q) { const f = forwardOf(q); return Math.asin(clamp(f[1], -1, 1)); }
/** Roll of a WebXR quaternion about its forward axis, positive tilting right. */
export function rollOf(q) {
  const rx = 1 - 2 * (q.y * q.y + q.z * q.z), ry = 2 * (q.x * q.y + q.w * q.z);
  return -Math.atan2(ry, Math.hypot(rx, 2 * (q.x * q.z - q.w * q.y)));
}

/** Where a ray meets the horizontal plane y = floorY, or null if it never does. */
export function rayFloor(o, d, floorY, maxDist = 12) {
  if (d[1] > -1e-4) return null;
  const t = (floorY - o[1]) / d[1];
  if (t < 0 || t > maxDist) return null;
  return [o[0] + d[0] * t, floorY, o[2] + d[2] * t];
}
export function xrToSim(p, origin) { return [p[0] - origin[0], -(p[2] - origin[2])]; }
export function simToXr(s, origin, z = 0) { return [s[0] + origin[0], z + origin[1], -s[1] + origin[2]]; }

/** 4x4 column-major inverse, or null if singular. */
export function invert4(m) {
  const a = m, o = new Array(16);
  o[0] = a[5]*a[10]*a[15]-a[5]*a[11]*a[14]-a[9]*a[6]*a[15]+a[9]*a[7]*a[14]+a[13]*a[6]*a[11]-a[13]*a[7]*a[10];
  o[4] = -a[4]*a[10]*a[15]+a[4]*a[11]*a[14]+a[8]*a[6]*a[15]-a[8]*a[7]*a[14]-a[12]*a[6]*a[11]+a[12]*a[7]*a[10];
  o[8] = a[4]*a[9]*a[15]-a[4]*a[11]*a[13]-a[8]*a[5]*a[15]+a[8]*a[7]*a[13]+a[12]*a[5]*a[11]-a[12]*a[7]*a[9];
  o[12] = -a[4]*a[9]*a[14]+a[4]*a[10]*a[13]+a[8]*a[5]*a[14]-a[8]*a[6]*a[13]-a[12]*a[5]*a[10]+a[12]*a[6]*a[9];
  o[1] = -a[1]*a[10]*a[15]+a[1]*a[11]*a[14]+a[9]*a[2]*a[15]-a[9]*a[3]*a[14]-a[13]*a[2]*a[11]+a[13]*a[3]*a[10];
  o[5] = a[0]*a[10]*a[15]-a[0]*a[11]*a[14]-a[8]*a[2]*a[15]+a[8]*a[3]*a[14]+a[12]*a[2]*a[11]-a[12]*a[3]*a[10];
  o[9] = -a[0]*a[9]*a[15]+a[0]*a[11]*a[13]+a[8]*a[1]*a[15]-a[8]*a[3]*a[13]-a[12]*a[1]*a[11]+a[12]*a[3]*a[9];
  o[13] = a[0]*a[9]*a[14]-a[0]*a[10]*a[13]-a[8]*a[1]*a[14]+a[8]*a[2]*a[13]+a[12]*a[1]*a[10]-a[12]*a[2]*a[9];
  o[2] = a[1]*a[6]*a[15]-a[1]*a[7]*a[14]-a[5]*a[2]*a[15]+a[5]*a[3]*a[14]+a[13]*a[2]*a[7]-a[13]*a[3]*a[6];
  o[6] = -a[0]*a[6]*a[15]+a[0]*a[7]*a[14]+a[4]*a[2]*a[15]-a[4]*a[3]*a[14]-a[12]*a[2]*a[7]+a[12]*a[3]*a[6];
  o[10] = a[0]*a[5]*a[15]-a[0]*a[7]*a[13]-a[4]*a[1]*a[15]+a[4]*a[3]*a[13]+a[12]*a[1]*a[7]-a[12]*a[3]*a[5];
  o[14] = -a[0]*a[5]*a[14]+a[0]*a[6]*a[13]+a[4]*a[1]*a[14]-a[4]*a[2]*a[13]-a[12]*a[1]*a[6]+a[12]*a[2]*a[5];
  o[3] = -a[1]*a[6]*a[11]+a[1]*a[7]*a[10]+a[5]*a[2]*a[11]-a[5]*a[3]*a[10]-a[9]*a[2]*a[7]+a[9]*a[3]*a[6];
  o[7] = a[0]*a[6]*a[11]-a[0]*a[7]*a[10]-a[4]*a[2]*a[11]+a[4]*a[3]*a[10]+a[8]*a[2]*a[7]-a[8]*a[3]*a[6];
  o[11] = -a[0]*a[5]*a[11]+a[0]*a[7]*a[9]+a[4]*a[1]*a[11]-a[4]*a[3]*a[9]-a[8]*a[1]*a[7]+a[8]*a[3]*a[5];
  o[15] = a[0]*a[5]*a[10]-a[0]*a[6]*a[9]-a[4]*a[1]*a[10]+a[4]*a[2]*a[9]+a[8]*a[1]*a[6]-a[8]*a[2]*a[5];
  const det = a[0]*o[0] + a[1]*o[4] + a[2]*o[8] + a[3]*o[12];
  if (Math.abs(det) < 1e-12) return null;
  for (let i = 0; i < 16; i++) o[i] /= det;
  return o;
}
const xform = (m, v) => [0, 1, 2, 3].map(r => m[r]*v[0] + m[4+r]*v[1] + m[8+r]*v[2] + m[12+r]*v[3]);

/**
 * A point in normalised device coordinates (-1..1, y up) to the sim floor
 * (z = 0), given the inverse of proj * view. Null if the ray misses the floor.
 */
export function floorFromNdc(invVP, nx, ny) {
  const a = xform(invVP, [nx, ny, -1, 1]), b = xform(invVP, [nx, ny, 1, 1]);
  const p = [a[0]/a[3], a[1]/a[3], a[2]/a[3]], q = [b[0]/b[3], b[1]/b[3], b[2]/b[3]];
  const dz = q[2] - p[2];
  if (dz > -1e-9) return null;
  const t = -p[2] / dz;
  if (t < 0) return null;
  return [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
}

// ── safe area ──────────────────────────────────────────────────────────────

export function pointInPolygon([x, y], poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}
export function centroid(poly) {
  const n = poly.length || 1;
  return [poly.reduce((s, p) => s + p[0], 0) / n, poly.reduce((s, p) => s + p[1], 0) / n];
}

/**
 * Hold a drive command inside a closed area. Turning is always allowed. A
 * forward or backward command that would carry the duck over the edge within
 * `look` metres is zeroed; outside the area, only a command that heads back
 * toward the middle is let through. `blocked` says why, for the caption.
 */
export function safeGate(pose, cmd, poly, look = 0.12) {
  if (!poly || poly.length < 3 || Math.abs(cmd.vx) < 1e-6) return { cmd, blocked: null };
  const dir = Math.sign(cmd.vx);
  const hx = Math.cos(pose.yaw) * dir, hy = Math.sin(pose.yaw) * dir;
  if (pointInPolygon([pose.x, pose.y], poly)) {
    if (pointInPolygon([pose.x + hx * look, pose.y + hy * look], poly)) return { cmd, blocked: null };
    return { cmd: { ...cmd, vx: 0 }, blocked: 'edge' };
  }
  const [cx, cy] = centroid(poly);
  if (hx * (cx - pose.x) + hy * (cy - pose.y) > 0) return { cmd, blocked: null };
  return { cmd: { ...cmd, vx: 0 }, blocked: 'outside' };
}

// ── what the duck is doing, in words ───────────────────────────────────────

/** Tilt of the body from upright, radians, from a MuJoCo [w,x,y,z] quaternion. */
export function tiltOf([w, x, y, z]) { return Math.acos(clamp(1 - 2 * (x * x + y * y), -1, 1)); }

export function duckState({ height, tilt, cmd, doing }) {
  if (tilt > 1.0) return 'fallen';
  if (doing) return 'doing';
  if (height < 0.09) return 'sitting';
  if (cmd && Math.abs(cmd.vx) > 0.02) return 'walking';
  if (cmd && Math.abs(cmd.vyaw) > 0.02) return 'turning';
  return 'standing';
}

/** The caption for a change of state, or null when it is not worth saying. */
export function stateCaption(prev, next, doing) {
  if (prev === next && next !== 'doing') return null;
  switch (next) {
    case 'fallen': return 'The duck fell over. Press Reset (R) to stand it up.';
    case 'doing': return prev === 'doing' ? null : `The duck is doing: ${doing}.`;
    case 'sitting': return prev === 'fallen' ? 'The duck is up again, sitting.' : 'The duck sat down.';
    case 'walking': return prev === 'fallen' ? 'The duck is up again and walking.' : 'The duck is walking.';
    case 'turning': return prev === 'fallen' ? 'The duck is up again and turning.' : 'The duck is turning.';
    case 'standing':
      return prev === 'fallen' ? 'The duck is up again.'
        : prev === 'sitting' ? 'The duck stood up.'
        : prev === 'doing' ? 'Done. The duck is standing.'
        : prev ? 'The duck stopped.' : 'The duck is standing.';
    default: return null;
  }
}
export function stateWords(state, doing) {
  return { fallen: 'Duck has fallen over', doing: `Doing: ${doing}`, sitting: 'Duck is sitting',
           walking: 'Duck is walking', turning: 'Duck is turning', standing: 'Duck is standing' }[state] || '';
}

// ── following a point (laser pointer) ──────────────────────────────────────

/**
 * Steer toward a floor point. The policy needs a real command before it walks
 * at all, so this is turn-then-walk with full forward speed, not a gentle
 * proportional approach; it stops inside `near` metres.
 */
export function steerTo(pose, target, speed, near = 0.1) {
  const dx = target[0] - pose.x, dy = target[1] - pose.y;
  const dist = Math.hypot(dx, dy);
  if (dist < near) return { vx: 0, vyaw: 0, dist };
  const bearing = wrapA(Math.atan2(dy, dx) - pose.yaw);
  return {
    vx: Math.abs(bearing) < 0.6 ? speed.fwd : 0,
    vyaw: clamp(bearing * 2, -1, 1) * speed.ang,
    dist,
  };
}

// ── race track ─────────────────────────────────────────────────────────────

/** Gates in order; a lap is every gate in turn and back through the first. */
export function makeRace(gates, radius = 0.15) {
  let next = 0, started = null, lap = 0, best = null, last = null;
  return {
    get next() { return next; }, get lap() { return lap; },
    get best() { return best; }, get last() { return last; }, get running() { return started !== null; },
    /** @returns a caption when something happened, else null */
    step([x, y], now) {
      const g = gates[next];
      if (Math.hypot(x - g[0], y - g[1]) > radius) return null;
      if (started === null) { started = now; next = 1; return 'Go! The clock is running. Gate 2 next.'; }
      if (next === 0) {
        const t = (now - started) / 1000;
        lap++; last = t; started = now; next = 1;
        const isBest = best === null || t < best;
        if (isBest) best = t;
        return `Lap ${lap}: ${t.toFixed(1)} s${isBest ? ', best so far' : ''}. Keep going.`;
      }
      next = (next + 1) % gates.length;
      return next === 0 ? 'Last gate. Back to gate 1 to finish the lap.' : `Gate ${next} done. Gate ${next + 1} next.`;
    },
  };
}

// ── posing with your hands ─────────────────────────────────────────────────

/**
 * Your head and right hand, relative to where they were when the mode began,
 * to the duck's head and neck: turn your head and it turns its head; nod and
 * it nods; raise your hand and it lifts its neck; tilt your wrist and it tilts
 * its head. Everything else stays standing. Clamped to each joint's travel.
 */
export function handPose({ yaw = 0, pitch = 0, lift = 0, roll = 0 }, names, home, lo, hi) {
  const q = home.slice();
  const set = (n, v) => { const k = names.indexOf(n); if (k >= 0) q[k] = clamp(home[k] + v, lo[k], hi[k]); };
  set('head_yaw', yaw);
  set('head_pitch', -pitch);
  set('neck_pitch', lift * 4);
  set('head_roll', roll);
  return q;
}

/** A pose in duck-pose/1, the Studio's own file shape, from 14 policy joints. */
export function poseFile(name, q14, names, allNames, allHome, about = '') {
  const angles = {};
  allNames.forEach((n, i) => { angles[n] = allHome[i]; });
  names.forEach((n, k) => { angles[n] = q14[k]; });
  return {
    format: 'duck-pose/1', id: (globalThis.crypto?.randomUUID?.() || String(Date.now())).toUpperCase(),
    name, about, units: 'radians', angles, madeAt: Date.now() / 1000, source: { kind: 'posed' },
  };
}

/** A name not already in the list: "Hand pose", "Hand pose 2", ... */
export function freshName(base, taken) {
  const set = new Set(taken.map(s => s.toLowerCase()));
  if (!set.has(base.toLowerCase())) return base;
  for (let i = 2; ; i++) if (!set.has(`${base} ${i}`.toLowerCase())) return `${base} ${i}`;
}

// ── the ghost of a plan ────────────────────────────────────────────────────

export const GHOST_TURN = 1.2;   // rad/s, about what the duck manages on the spot
export const GHOST_WALK = 0.15;  // m/s, what the duck covers at full command

/** Turn to face the spot, then walk to it. Duration in seconds. */
export function ghostWalkTime(from, to) {
  const d = Math.hypot(to[0] - from.x, to[1] - from.y);
  const turn = Math.abs(wrapA(Math.atan2(to[1] - from.y, to[0] - from.x) - from.yaw));
  return turn / GHOST_TURN + d / GHOST_WALK;
}
/** Where the ghost is `t` seconds into a walk plan: {x, y, yaw, walking}. */
export function ghostWalkAt(from, to, t) {
  const want = Math.atan2(to[1] - from.y, to[0] - from.x);
  const dyaw = wrapA(want - from.yaw);
  const tTurn = Math.abs(dyaw) / GHOST_TURN;
  if (t < tTurn) return { x: from.x, y: from.y, yaw: from.yaw + Math.sign(dyaw) * GHOST_TURN * t, walking: false };
  const d = Math.hypot(to[0] - from.x, to[1] - from.y);
  const s = Math.min((t - tTurn) * GHOST_WALK, d);
  return { x: from.x + Math.cos(want) * s, y: from.y + Math.sin(want) * s, yaw: want, walking: s < d };
}
/** A small stepping motion for the ghost's legs, so a walk reads as a walk. */
export function gaitPose(home, names, phase) {
  const q = home.slice(), s = Math.sin(phase);
  const add = (n, v) => { const k = names.indexOf(n); if (k >= 0) q[k] += v; };
  add('left_hip_pitch', 0.25 * s); add('left_knee', 0.3 * Math.max(0, s));
  add('right_hip_pitch', 0.25 * s); add('right_knee', -0.3 * Math.max(0, -s));
  return q;
}

// ── the ball ───────────────────────────────────────────────────────────────

/** A spot `dist` metres in front of the duck. */
export function inFront(pose, dist = 0.16) {
  return [pose.x + Math.cos(pose.yaw) * dist, pose.y + Math.sin(pose.yaw) * dist];
}
/**
 * Where the ball must be, in the duck's own frame, for a kick to reach it.
 * Measured in this sim: 10 to 12.5 cm ahead and 3.5 to 6 cm to the side of
 * the kicking foot sends the ball 35 to 90 cm; 16 cm ahead, or dead centre,
 * the foot misses it entirely.
 */
export const KICK_SPOT = { fwd: 0.11, side: 0.045 };
export function ballInDuckFrame(pose, ball) {
  const dx = ball[0] - pose.x, dy = ball[1] - pose.y;
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return { fwd: c * dx + s * dy, side: -s * dx + c * dy };
}
export function kickReady(pose, ball) {
  const b = ballInDuckFrame(pose, ball);
  const ok = b.fwd >= 0.095 && b.fwd <= 0.13 && Math.abs(b.side) >= 0.025 && Math.abs(b.side) <= 0.065;
  return { ok, fwd: b.fwd, side: b.side };
}
/** The ball spot in front of the left (side +1) or right (side -1) foot. */
export function kickBallSpot(pose, side = 1) {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return [pose.x + c * KICK_SPOT.fwd - s * KICK_SPOT.side * side, pose.y + s * KICK_SPOT.fwd + c * KICK_SPOT.side * side];
}
/** Where the duck should stand, facing the ball, to kick it with that foot. */
export function kickLineUp(pose, ball, side) {
  const yaw = Math.atan2(ball[1] - pose.y, ball[0] - pose.x);
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return { x: ball[0] - (c * KICK_SPOT.fwd - s * KICK_SPOT.side * side),
           y: ball[1] - (s * KICK_SPOT.fwd + c * KICK_SPOT.side * side), yaw };
}

/** Which kick reaches a ball: the foot on the ball's side of the duck. */
export function kickSide(pose, ball) {
  const lateral = -Math.sin(pose.yaw) * (ball[0] - pose.x) + Math.cos(pose.yaw) * (ball[1] - pose.y);
  return lateral >= 0 ? 'kick_left' : 'kick_right';
}

// ── drawing helpers ────────────────────────────────────────────────────────

/** A ring of segments around a floor point, for markers. */
export function ring([x, y], r, n = 16) {
  const out = [];
  for (let i = 0; i < n; i++) {
    const a = 2 * Math.PI * i / n, b = 2 * Math.PI * (i + 1) / n;
    out.push([[x + r * Math.cos(a), y + r * Math.sin(a)], [x + r * Math.cos(b), y + r * Math.sin(b)]]);
  }
  return out;
}
/** Segments joining points; closed adds the last-to-first one. */
export function path(points, closed = false) {
  const out = [];
  for (let i = 1; i < points.length; i++) out.push([points[i - 1], points[i]]);
  if (closed && points.length > 2) out.push([points[points.length - 1], points[0]]);
  return out;
}
