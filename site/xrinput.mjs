// In-headset control of the practice duck: the input rules, with no DOM, no
// WebGL and no WebXR objects in them, so sim/xrcheck.mjs can run every rule in
// node without a headset.
//
// xr.js turns each XRInputSource into a plain object once a frame:
//
//   { key, handedness: 'left'|'right'|'none', hand: bool,
//     axes: number[]|null, selecting: bool, squeezing: bool, pos: [x,y,z]|null }
//
// and makeXRInput().update(sources, { now, headYaw }) answers with a stick
// deflection and any discrete events. The rules:
//
//   thumbstick, either controller   drive, the same as the on-screen stick
//   pinch (or trigger) and move     drive: hand forward walks, hand sideways turns
//   quick right pinch / trigger     do the selected pose or move
//   quick left pinch / trigger      select the next one
//   squeeze (grip button)           confirm (Go, Close, Kick, Start)
//   pinch held still for 0.6 s      confirm, the same, for hands with no grip
//
// A pinch is a tap if it is short and the hand barely moved; a drag if the
// hand moved; a hold if it stayed still for HOLD_MS. A pinch that was held
// still for longer than TAP_MS but less than HOLD_MS fires nothing, which is
// a way to back out of a pinch.
//
// Each source may also carry `ray: { o: [x,y,z], d: [x,y,z] }`, where it
// points. Taps report the ray from the moment the pinch began, so a quick
// pinch lands on what you were pointing at, not where the hand drifted to.

export const STICK_DEADZONE = 0.12;   // the on-screen stick's own dead band
export const TAP_MS = 350;
export const TAP_TRAVEL = 0.03;       // metres of hand travel that still count as a tap
export const PINCH_REACH = 0.15;      // metres of hand travel for full stick
export const HOLD_MS = 600;           // a still pinch this long is a confirm

/**
 * A unit stick deflection to the walk/turn command, exactly as the on-screen
 * stick in sim.js maps it. Up is negative y, as on every stick and pad.
 * `speed` is intents.js speeds(): { fwd, back (negative), ang }.
 */
export function stickToCommand(x, y, speed, dead = STICK_DEADZONE) {
  if (Math.hypot(x, y) < dead) return { vx: 0, vyaw: 0 };
  return {
    vx: -y > 0 ? -y * speed.fwd : -y * -speed.back,
    vyaw: -x * speed.ang,
  };
}

/**
 * The thumbstick of an XR controller. The WebXR "xr-standard" mapping puts the
 * thumbstick on axes 2 and 3 and leaves 0 and 1 for a touchpad, which most
 * current controllers do not have; older mappings put the stick on 0 and 1.
 * Whichever pair is deflected further wins.
 */
export function thumbstickOf(axes) {
  if (!axes || !axes.length) return [0, 0];
  const a = [axes[0] || 0, axes[1] || 0];
  const b = [axes[2] || 0, axes[3] || 0];
  return Math.hypot(...b) >= Math.hypot(...a) ? b : a;
}

/** Heading of a WebXR orientation quaternion, radians about +y; 0 looks down -z. */
export function yawOf(q) {
  const fx = -2 * (q.x * q.z + q.w * q.y);
  const fz = -(1 - 2 * (q.x * q.x + q.y * q.y));
  return Math.atan2(-fx, -fz);
}

/**
 * Hand travel since the pinch began, as a stick deflection in the frame of
 * the way the head faced when the pinch began. Forward (away from you) is
 * stick up, which walks the duck forward; right is stick right, which turns
 * it right. Height is ignored. Clamped to the unit circle.
 */
export function pinchToStick(start, pos, yaw, reach = PINCH_REACH) {
  const dx = pos[0] - start[0], dz = pos[2] - start[2];
  const fwd = dx * -Math.sin(yaw) + dz * -Math.cos(yaw);
  const side = dx * Math.cos(yaw) + dz * -Math.sin(yaw);
  let x = side / reach, y = -fwd / reach;
  const len = Math.hypot(x, y);
  if (len > 1) { x /= len; y /= len; }
  return [x, y];
}

/** 'tap' for a short pinch that barely moved, otherwise 'drag'. */
export function classifyPinch(ms, travel) {
  return ms < TAP_MS && travel < TAP_TRAVEL ? 'tap' : 'drag';
}

/** Which way a released tap goes. Left hand selects; anything else does. */
export function tapEvent(handedness) {
  return handedness === 'left' ? 'next' : 'do';
}

/** What a released pinch was: 'tap', 'hold', 'drag' or 'none' (backed out). */
export function releaseKind(ms, travel) {
  if (travel >= TAP_TRAVEL) return 'drag';
  if (ms < TAP_MS) return 'tap';
  if (ms >= HOLD_MS) return 'hold';
  return 'none';
}

/**
 * The per-frame input state machine. Remembers each source's pinch between
 * frames; everything else is recomputed every frame.
 */
export function makeXRInput() {
  const mem = new Map();   // key -> { selecting, squeezing, start, t0, yaw, travel, dragging }
  return {
    update(sources, { now, headYaw = 0 }) {
      const events = [], taps = [], held = [];
      let stick = [0, 0], from = null, pointer = null;
      const take = (s, why) => {
        if (Math.hypot(...s) > Math.hypot(...stick)) { stick = s; from = why; }
      };
      const seen = new Set();
      for (const src of sources) {
        seen.add(src.key);
        const m = mem.get(src.key) || { selecting: false, squeezing: false };
        if (src.axes) take(thumbstickOf(src.axes), 'stick');
        if (src.ray && (!pointer || src.handedness === 'right')) pointer = src.ray;

        if (src.selecting && !m.selecting) {
          m.start = src.pos ? src.pos.slice() : null;
          m.t0 = now; m.yaw = headYaw; m.travel = 0; m.dragging = false;
          m.ray = src.ray || null;
        }
        if (src.selecting) held.push({ key: src.key, handedness: src.handedness, ray: src.ray || m.ray || null });
        if (src.selecting && m.start && src.pos) {
          m.travel = Math.max(m.travel, Math.hypot(src.pos[0] - m.start[0], src.pos[1] - m.start[1], src.pos[2] - m.start[2]));
          if (classifyPinch(now - m.t0, m.travel) === 'drag') m.dragging = true;
          if (m.dragging) take(pinchToStick(m.start, src.pos, m.yaw), 'pinch');
        }
        if (!src.selecting && m.selecting) {
          // A source with no position (some transient pointers) can still tap.
          const kind = releaseKind(now - (m.t0 ?? now), m.travel || 0);
          if (kind === 'tap') {
            const ev = tapEvent(src.handedness);
            events.push(ev); taps.push({ ev, ray: m.ray || src.ray || null, handedness: src.handedness });
          } else if (kind === 'hold') {
            events.push('confirm'); taps.push({ ev: 'confirm', ray: m.ray || null, handedness: src.handedness });
          }
          m.start = null; m.dragging = false;
        }
        if (src.squeezing && !m.squeezing) { events.push('confirm'); taps.push({ ev: 'confirm', ray: src.ray || null, handedness: src.handedness }); }

        m.selecting = !!src.selecting; m.squeezing = !!src.squeezing;
        mem.set(src.key, m);
      }
      // A source that vanished mid-pinch (hand out of view) must not leave the
      // duck walking: forget it rather than replaying its last drag.
      for (const k of [...mem.keys()]) if (!seen.has(k)) mem.delete(k);
      return { stick, from, events, taps, held, pointer };
    },
  };
}

// ── the selection: saved poses first, then the built-in moves ──────────────

/**
 * `poses` are duck-pose/1 files; `moves` are sim.js ALL_MOVES entries; `modes`
 * are play.mjs MODES, listed first when given.
 */
export function buildMenu(moves, poses, modes = []) {
  return [
    ...modes.map(m => ({ kind: 'mode', id: m.id, label: m.label })),
    ...poses.map(p => ({ kind: 'pose', id: p.id, label: p.name, pose: p })),
    ...moves.map(m => ({ kind: 'move', id: m.id, label: m.label })),
  ];
}

export function nextIndex(i, n) { return n ? (i + 1) % n : 0; }

/** A duck-pose/1 file to the 14 policy joints, clamped, missing joints at home. */
export function poseToQ(p, names, home, lo, hi) {
  return names.map((n, k) => {
    const v = typeof p.angles?.[n] === 'number' ? p.angles[n] : home[k];
    return Math.min(Math.max(v, lo[k]), hi[k]);
  });
}

/** Go to a pose, hold it, come back to standing: one keyframe track. */
export function poseTrack(q, home, move = 0.8, hold = 1.2) {
  return [
    { t: move, pose: q.slice() },
    { t: move + hold, pose: q.slice() },
    { t: move + hold + 0.6, pose: home.slice() },
  ];
}

// ── what the headset shows ─────────────────────────────────────────────────

/** A drive command in words, or null when the duck is not being driven. */
export function describeDrive(cmd, eps = 0.02) {
  const parts = [];
  if (cmd.vx > eps) parts.push('walking forward');
  else if (cmd.vx < -eps) parts.push('walking back');
  if (cmd.vyaw > eps) parts.push('turning left');
  else if (cmd.vyaw < -eps) parts.push('turning right');
  return parts.length ? parts.join(', ') : null;
}

/**
 * The caption, as at most three lines: what the duck is doing, what is
 * selected, and how to use it. The page's own status line wins the first line
 * whenever it has something to say, so every message the flat page shows in
 * text is shown in the headset too.
 */
export function captionLines({ status, playing, driving, selected, hands }) {
  const doing = status ? status
    : playing ? `Doing: ${playing}`
    : driving ? `Duck is ${driving}`
    : 'Duck is standing';
  const sel = selected ? `Selected: ${selected}` : 'Nothing to select';
  const how = hands
    ? 'Right pinch: do it. Left pinch: next. Pinch and move: walk.'
    : 'Trigger: do it. Grip: next. Stick: walk.';
  return [doing, sel, how];
}

/** Greedy word wrap, so a long status message does not run off the panel. */
export function wrap(text, max) {
  const out = [];
  let line = '';
  for (const w of String(text).split(/\s+/).filter(Boolean)) {
    if (!line) line = w;
    else if (line.length + 1 + w.length <= max) line += ' ' + w;
    else { out.push(line); line = w; }
  }
  if (line) out.push(line);
  return out;
}

/**
 * Lazy follow for the caption panel: it stays put while you look around a
 * little, and is dragged along once your head turns more than `slack` away,
 * so the text is never behind you and never swims with every small movement.
 */
export function followYaw(panelYaw, headYaw, slack = 0.5) {
  let d = headYaw - panelYaw;
  d = Math.atan2(Math.sin(d), Math.cos(d));
  if (Math.abs(d) <= slack) return panelYaw;
  return panelYaw + d - Math.sign(d) * slack;
}
