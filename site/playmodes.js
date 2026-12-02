// Play modes for the practice duck, on the page and in a headset.
//
// The rules are in play.mjs and xrinput.mjs, where the headless checks can
// reach them. This file is the state and the wiring: which mode is on, what a
// click on the floor or a pinch means in it, the markers and the ghost duck
// to draw, and the captions. Everything the simulator owns comes in through
// `host`, the same way sequence.js gets its runner host, so nothing here
// reaches into sim.js.
import * as P from './play.mjs';
import { buildMenu, nextIndex, poseToQ, poseTrack } from './xrinput.mjs';
import { poseAt } from './intent.mjs';
import * as R from './reacts.mjs';
import { jsonIn } from './chat.mjs';

const LEVEL_KEY = 'talk.reactLevel';   // the same key Duck Studio's iPhone app uses
const CHAT_KEY = 'studio.chat.v1';

const POSES = 'studio.poses.v1';
// "Send to a spot" is about where, not which way: any heading will do.
const SPOT_TOL = { pos: 0.06, yaw: Math.PI };
const C = {
  spot: [1.0, 0.82, 0.1], plan: [0.95, 0.95, 0.95], safe: [0.2, 0.85, 0.35], safeHit: [0.95, 0.25, 0.2],
  laser: [1.0, 0.1, 0.1], race: [0.25, 0.55, 1.0], raceNext: [1.0, 0.82, 0.1], ghost: [0.55, 0.8, 1.0],
};

export function makePlay(host) {
  let mode = 'drive';
  const st = {
    spot: null,                 // [x, y] the last spot sent to
    plan: null,                 // { kind: 'walk'|'motion', from, to, frames, dur, t0 }
    hand: null,                 // { base: {...}, inputs: {yaw,pitch,lift,roll}, q }
    safe: { pts: [], closed: false, blocked: null },
    laser: { target: null, on: false },
    race: { gates: [], closed: false, game: null },
  };
  let ghost = null, ghostModel = null;
  let state = null, lastCaption = { text: '', at: -1e9 }, captionLog = [];
  let wasGoto = false, pendingKick = null, inXR = false;
  // XR selection
  let menu = [], sel = 0, hands = false;
  // the duck reacts to what is said
  const talk = {
    level: (() => { try { const l = localStorage.getItem(LEVEL_KEY); return R.LEVELS.includes(l) ? l : R.DEFAULT_LEVEL; } catch { return R.DEFAULT_LEVEL; } })(),
    useModel: false, pending: null, example: 0, listening: false,
  };

  // ── captions ──────────────────────────────────────────────────────────────
  function caption(text) {
    if (!text) return;
    lastCaption = { text, at: performance.now() };
    captionLog.push(text); if (captionLog.length > 20) captionLog.shift();
    host.onCaption?.(text);
  }
  const recent = (ms = 5000) => performance.now() - lastCaption.at < ms ? lastCaption.text : '';

  // ── modes ─────────────────────────────────────────────────────────────────
  function setMode(id) {
    if (id === mode) return;
    if (mode === 'laser') { st.laser.on = false; host.setDrive(null); }
    if (mode === 'plan') st.plan = null;
    mode = id;
    if (id === 'posehand') st.hand = { base: null, inputs: {}, q: null };
    const m = P.modeById(id);
    // In a headset the hint line already says what to do, so the caption is short.
    caption(m ? (inXR ? `Mode: ${m.label}.` : `Mode: ${m.label}. ${m.flat}`) : 'Mode: drive. Use the sticks, the keys, or the moves.');
    host.onChange?.();
  }

  function stopAll() {
    st.laser.on = false; host.setDrive(null); host.stopGoto();
  }

  /** The main action, at a floor point (sim [x, y]) or null when nothing was pointed at. */
  async function doAt(pt) {
    switch (mode) {
      case 'spot': {
        if (!pt) return caption('Point at the floor to pick a spot.');
        const p = host.pose();
        st.spot = pt;
        host.goto(pt[0], pt[1], Math.atan2(pt[1] - p.y, pt[0] - p.x), SPOT_TOL);
        wasGoto = true;
        return caption(`Walking to the spot, ${Math.round(Math.hypot(pt[0] - p.x, pt[1] - p.y) * 100)} cm away.`);
      }
      case 'plan': {
        if (!pt) return caption('Point at the floor to plan a walk.');
        const from = host.pose();
        st.plan = { kind: 'walk', from, to: pt, dur: P.ghostWalkTime(from, pt), t0: performance.now() };
        return caption(`Planned: walk ${Math.round(Math.hypot(pt[0] - from.x, pt[1] - from.y) * 100)} cm. The see-through duck shows it. Go runs it.`);
      }
      case 'posehand': return keepHandPose();
      case 'safe': {
        if (st.safe.closed) { st.safe = { pts: [], closed: false, blocked: null }; caption('Safe area cleared. Add corners for a new one.'); }
        if (!pt) return caption('Point at the floor to add a corner.');
        st.safe.pts.push(pt);
        const n = st.safe.pts.length;
        return caption(n < 3 ? `Corner ${n}. Add ${3 - n} more, then close.` : `Corner ${n}. Close the area when you are done.`);
      }
      case 'laser': {
        if (!pt) return;
        st.laser.target = pt; st.laser.on = true;
        return;
      }
      case 'ball': {
        const at = pt || P.kickBallSpot(host.pose(), 1);
        if (!host.placeBall(at[0], at[1])) return caption('This scene has no ball.');
        return caption(pt ? 'Ball placed. Kick walks the duck up to it and kicks.' : 'Ball placed in front of the left foot. Kick!');
      }
      case 'race': {
        if (st.race.closed) { st.race = { gates: [], closed: false, game: null }; caption('Track cleared. Add gates for a new one.'); }
        if (!pt) return caption('Point at the floor to add a gate.');
        st.race.gates.push(pt);
        const n = st.race.gates.length;
        return caption(n < 3 ? `Gate ${n}. Add ${3 - n} more, then start.` : `Gate ${n}. Start when you are done.`);
      }
      case 'help': return caption(P.cheatSheet(hands).join(' '));
      case 'talk': return listenOnce();
      default: return;
    }
  }

  // ── the duck reacts to what is said ──────────────────────────────────────
  function setLevel(l) {
    if (!R.LEVELS.includes(l)) return;
    talk.level = l;
    try { localStorage.setItem(LEVEL_KEY, l); } catch {}
    caption(`Reactions: ${R.LEVEL_WORDS[l]}.`);
  }

  /** The chat model, only if the person turned the tiebreak on AND set up a provider. */
  function chatSettings() {
    if (!talk.useModel) return null;
    let s; try { s = JSON.parse(localStorage.getItem(CHAT_KEY) || 'null'); } catch { s = null; }
    if (!s || !s.provider) return null;
    if (s.provider !== 'ollama' && !s.key) return null;
    return s;
  }

  async function hear(text, heardBy = 'typed') {
    const said = String(text || '').trim();
    if (!said) return null;
    caption(heardBy === 'speech' ? `Heard: "${said}"` : `You said: "${said}"`);
    if (talk.level === 'off') { caption('Reactions are off. Turn them on to see the duck react.'); return null; }
    if (talk.pending) cancelReaction(true);
    const rules = R.pick(said);
    let model = null;
    const settings = R.shouldAskModel(talk.level, rules) ? chatSettings() : null;
    if (settings) {
      try {
        const reply = await host.askChat(settings, R.INSTRUCTIONS + R.JSON_ASK, said);
        const j = jsonIn(reply);
        model = j ? R.read(j.reaction, j.sureness, 'chat') : null;
      } catch (err) { caption(`The chat model could not be asked: ${err.message}`); }
    }
    const final = R.admits(R.combine(rules, model), talk.level);
    if (!final) { caption(R.combine(rules, model) ? R.HELD : R.NEUTRAL); return null; }
    startCountdown(final, said, heardBy);
    return final;
  }

  function reactionPose(reaction) {
    const r = host.ranges(), names = host.names(), home = host.home();
    const mine = R.findPose(reaction, savedPoses());
    if (mine) return poseToQ(mine, names, home, r.lo, r.hi);
    const allNames = host.allNames();
    const q15 = R.builtInPose(reaction, allNames, host.allHome());
    // The browser sim drives the 14 policy joints; the beak is not simulated here.
    return names.map((n, k) => Math.min(Math.max(q15[allNames.indexOf(n)], r.lo[k]), r.hi[k]));
  }

  function startCountdown(p, said = '', heardBy = 'typed') {
    const q = reactionPose(p.reaction);
    let left = 3;
    talk.pending = { pick: p, q, left, said: said ? `${heardBy === 'speech' ? 'Heard' : 'You said'}: "${said}"` : '' };
    caption(R.countdown(p, left));
    host.onChange?.();
    talk.pending.timer = setInterval(async () => {
      if (!talk.pending) return;
      left -= 1; talk.pending.left = left;
      if (left > 0) { caption(R.countdown(p, left)); return; }
      clearInterval(talk.pending.timer);
      talk.pending = null;
      host.onChange?.();
      const ok = await host.playTrack(poseTrack(q, host.home(), 0.6, 1.4));
      caption(ok ? R.caption(p, 'the chat model read your words that way') : 'The duck is busy, so it did not react this time.');
    }, 1000);
  }

  function cancelReaction(quiet = false) {
    if (!talk.pending) return false;
    clearInterval(talk.pending.timer);
    talk.pending = null;
    host.onChange?.();
    if (!quiet) caption(R.CANCELLED);
    return true;
  }

  /** One sentence from the microphone, or the next example when the browser has no speech recognition. */
  async function listenOnce() {
    if (talk.listening) return;
    if (!host.canListen()) {
      const ex = R.EXAMPLES[talk.example++ % R.EXAMPLES.length];
      caption('This browser has no speech recognition, so here is an example sentence instead.');
      return hear(ex, 'example');
    }
    talk.listening = true;
    caption('Listening. Say one sentence.');
    try {
      const said = await host.listen(partial => caption(`Hearing: "${partial}"`));
      if (said) await hear(said, 'speech');
      else caption('Heard nothing. Try again.');
    } catch (err) {
      caption(`Could not listen: ${err.message || err}. Use the text box or the example buttons.`);
    } finally { talk.listening = false; }
  }

  async function confirm() {
    if (talk.pending) return cancelReaction();
    switch (mode) {
      case 'plan': {
        const pl = st.plan;
        if (!pl) return caption('Nothing planned yet. Point at the floor first.');
        st.plan = null;
        if (pl.kind === 'walk') {
          const p = host.pose();
          host.goto(pl.to[0], pl.to[1], Math.atan2(pl.to[1] - p.y, pl.to[0] - p.x), SPOT_TOL);
          st.spot = pl.to; wasGoto = true;
          return caption('Go: the duck is walking the plan.');
        }
        const ok = await host.playTrack(pl.frames);
        return caption(ok ? `Go: the duck is doing ${pl.name}.` : 'The duck is busy. Try again when it has finished.');
      }
      case 'posehand': return keepHandPose();
      case 'safe': {
        if (st.safe.pts.length < 3) return caption('A safe area needs at least 3 corners.');
        st.safe.closed = true;
        return caption(`Safe area closed, ${st.safe.pts.length} corners. The duck will stop at the edge.`);
      }
      case 'ball': {
        const b = host.ballPos();
        if (!b) return caption('Put the ball down first.');
        const p = host.pose();
        const id = P.kickSide(p, b);
        if (P.kickReady(p, b).ok) return kick(id);
        // Out of reach: walk to the spot a kick works from, then kick.
        const side = id === 'kick_left' ? 1 : -1;
        const t = P.kickLineUp(p, b, side);
        pendingKick = id;
        host.goto(t.x, t.y, t.yaw);
        wasGoto = false;
        return caption('Walking up to the ball to kick it.');
      }
      case 'race': {
        if (st.race.gates.length < 3) return caption('A track needs at least 3 gates.');
        st.race.closed = true; st.race.game = P.makeRace(st.race.gates);
        return caption('Race ready. Drive through gate 1 to start the clock.');
      }
      default: return caption('Nothing to confirm in this mode.');
    }
  }

  function kick(id) {
    host.request(id);
    return caption(id === 'kick_left' ? 'Kicking with the left foot.' : 'Kicking with the right foot.');
  }

  function clear() {
    if (mode === 'safe') st.safe = { pts: [], closed: false, blocked: null };
    if (mode === 'race') st.race = { gates: [], closed: false, game: null };
    if (mode === 'plan') st.plan = null;
    if (mode === 'spot') { st.spot = null; host.stopGoto(); }
    if (mode === 'laser') { st.laser = { target: null, on: false }; host.setDrive(null); }
    if (mode === 'posehand') st.hand = { base: null, inputs: {}, q: null };
    caption('Cleared.');
  }

  /** Ghost the Studio's current motion (plan mode, on the page). */
  function planMotion(frames, name = 'the Studio motion') {
    if (!frames || !frames.length) return caption('Make a motion in the Poses panel first.');
    st.plan = { kind: 'motion', frames, name, dur: frames[frames.length - 1].t + 0.6, t0: performance.now() };
    if (mode !== 'plan') { mode = 'plan'; host.onChange?.(); }
    caption(`Planned: ${name}. The see-through duck shows it. Go runs it.`);
  }

  function setHandInputs(inputs) {
    if (!st.hand) st.hand = { base: null, inputs: {}, q: null };
    st.hand.inputs = { ...st.hand.inputs, ...inputs };
    const r = host.ranges();
    st.hand.q = P.handPose(st.hand.inputs, host.names(), host.home(), r.lo, r.hi);
  }

  function keepHandPose() {
    const q = st.hand && st.hand.q;
    if (!q) return caption('Move your head or hand (or drag in the picture) first.');
    const poses = savedPoses();
    const name = P.freshName('Hand pose', poses.map(p => p.name));
    poses.push(P.poseFile(name, q, host.names(), host.allNames(), host.allHome(), 'made with your hands'));
    try { localStorage.setItem(POSES, JSON.stringify(poses)); } catch { return caption('This browser would not save the pose.'); }
    window.dispatchEvent(new Event('studio-poses-changed'));
    buildXRMenu(true);
    return caption(`Kept "${name}" in your poses.`);
  }

  function savedPoses() {
    try { return JSON.parse(localStorage.getItem(POSES) || '[]').filter(p => p && p.format === 'duck-pose/1'); }
    catch { return []; }
  }

  // ── each frame ────────────────────────────────────────────────────────────
  /** Called once per frame by the page or the headset loop. */
  function update(now) {
    const pose = host.pose();
    const doing = host.doing();
    const next = P.duckState({ height: host.height(), tilt: P.tiltOf(host.quat()), cmd: host.cmd(), doing });
    const said = P.stateCaption(state, next, doing);
    // Walking and turning flicker on and off with the stick; say them only
    // when they follow standing still, so the captions are not a strobe.
    if (said && !(['walking', 'turning'].includes(next) && ['walking', 'turning'].includes(state))) caption(said);
    state = next;

    const g = host.gotoState();
    const why = () => String(g.note || '').replace(/^could not get there\s*\u2014\s*/i, '').replace(/\u2014/g, ',').replace(/\u00b0/g, ' degrees');
    if (wasGoto && g.state !== 'running') {
      wasGoto = false;
      caption(g.state === 'failed' ? `Could not get there: ${why()}.` : 'Reached the spot.');
    }
    if (pendingKick && g.state !== 'running') {
      const id = pendingKick; pendingKick = null;
      const b = host.ballPos();
      if (g.state === 'failed') caption(`Could not line up with the ball: ${why()}.`);
      else if (b && P.kickReady(pose, b).ok) kick(P.kickSide(pose, b));
      else caption('Lined up, but not quite close enough to kick. Nudge the duck and press Kick again.');
    }
    if (mode === 'laser' && st.laser.on && st.laser.target) {
      const c = P.steerTo(pose, st.laser.target, host.speed());
      host.setDrive(c.dist < 0.1 ? { vx: 0, vyaw: 0 } : { vx: c.vx, vyaw: c.vyaw });
    }
    if (st.race.game) {
      const said2 = st.race.game.step([pose.x, pose.y], now);
      if (said2) caption(said2);
    }
  }

  /** The safe area, applied to the final drive command every control frame. */
  function gate(cmd) {
    if (!st.safe.closed) return cmd;
    const r = P.safeGate(host.pose(), cmd, st.safe.pts);
    if (r.blocked && r.blocked !== st.safe.blocked) {
      caption(r.blocked === 'edge' ? 'Stopped at the edge of the safe area. Turn to go another way.'
                                   : 'The duck is outside the safe area. Only moves back toward it are allowed.');
    }
    st.safe.blocked = r.blocked;
    return r.cmd;
  }

  // ── what to draw ──────────────────────────────────────────────────────────
  function marks() {
    const out = [];
    const segs = (list, color, w) => { for (const seg of list) out.push({ seg, color, w }); };
    if (st.spot && host.gotoState().state === 'running') segs(P.ring(st.spot, 0.05), C.spot, 0.01);
    if (st.plan && st.plan.kind === 'walk') {
      const p = st.plan.from;
      segs(P.path([[p.x, p.y], st.plan.to]), C.plan, 0.006);
      segs(P.ring(st.plan.to, 0.05), C.plan, 0.01);
    }
    if (st.safe.pts.length) {
      const col = st.safe.blocked ? C.safeHit : C.safe;
      segs(P.path(st.safe.pts, st.safe.closed), col, 0.012);
      for (const p of st.safe.pts) out.push({ dot: [p[0], p[1], 0.012], r: 0.012, color: col });
    }
    if (mode === 'laser' && st.laser.target) out.push({ dot: [st.laser.target[0], st.laser.target[1], 0.01], r: 0.015, color: C.laser });
    if (st.race.gates.length) {
      segs(P.path(st.race.gates, st.race.closed), C.race, 0.006);
      st.race.gates.forEach((p, i) => {
        const nx = st.race.game ? st.race.game.next : -1;
        segs(P.ring(p, 0.15, 20), i === nx ? C.raceNext : C.race, i === nx ? 0.012 : 0.008);
      });
    }
    return out;
  }

  /** The ghost duck for this frame (an MjData), or null when there is none. */
  function ghostData(now) {
    let q = null, root = null;
    const p = host.pose();
    if (st.plan) {
      const t = ((now - st.plan.t0) / 1000) % (st.plan.dur + 1.0);
      if (st.plan.kind === 'walk') {
        const w = P.ghostWalkAt(st.plan.from, st.plan.to, t);
        root = w;
        q = w.walking ? P.gaitPose(host.home(), host.names(), t * 9) : host.home();
      } else {
        q = poseAt(st.plan.frames, t, host.home());
        root = p;
      }
    } else if (mode === 'posehand' && st.hand && st.hand.q) {
      q = st.hand.q; root = p;
    }
    if (!q) return null;
    const model = host.model(), data = host.data(), D = host.duck();
    if (!ghost || ghostModel !== model) { ghost = host.newData(); ghostModel = model; }
    ghost.qpos.set(data.qpos);
    const f = D.freeQpos;
    ghost.qpos[f] = root.x; ghost.qpos[f + 1] = root.y;
    // A plan's ghost stands up straight at standing height, whatever the duck
    // is doing now; a pose ghost stands where the duck stands.
    if (st.plan && st.plan.kind === 'walk') {
      ghost.qpos[f + 2] = Math.max(data.qpos[f + 2], 0.11);
      ghost.qpos[f + 3] = Math.cos(root.yaw / 2); ghost.qpos[f + 4] = 0; ghost.qpos[f + 5] = 0; ghost.qpos[f + 6] = Math.sin(root.yaw / 2);
    }
    for (let k = 0; k < 14; k++) ghost.qpos[D.qpos[k]] = q[k];
    host.forward(ghost);
    return ghost;
  }

  // ── the headset ───────────────────────────────────────────────────────────
  /** Entering a headset: the list starts at the mode already on, or at Controls help. */
  function startXR() {
    inXR = true;
    buildXRMenu();
    const i = menu.findIndex(m => m.kind === 'mode' && m.id === mode);
    selectXR(i >= 0 ? i : 0);
  }
  function endXR() { inXR = false; }

  function buildXRMenu(keep = false) {
    const cur = menu[sel];
    menu = buildMenu(host.moves(), savedPoses(), P.MODES);
    if (keep && cur) { const i = menu.findIndex(m => m.kind === cur.kind && m.id === cur.id); sel = i >= 0 ? i : 0; }
    else sel = 0;
  }
  function selectXR(i) {
    sel = i;
    const item = menu[sel];
    if (!item) return;
    if (item.kind === 'mode') setMode(item.id);
    else { if (mode !== 'drive') setMode('drive'); caption(`Selected: ${item.label}. Right pinch or trigger does it.`); }
  }
  function doItem(item) {
    if (!item) return;
    if (item.kind === 'move') return host.request(item.id);
    const r = host.ranges();
    const q = poseToQ(item.pose, host.names(), host.home(), r.lo, r.hi);
    host.playTrack(poseTrack(q, host.home())).then(ok => {
      caption(ok ? `The duck is doing your pose "${item.label}".` : 'The duck is busy. Try again when it has finished.');
    });
  }

  const floorOf = (ray, origin) => {
    if (!ray) return null;
    const hit = P.rayFloor(ray.o, ray.d, origin[1]);
    return hit ? P.xrToSim(hit, origin) : null;
  };

  /**
   * One headset frame. `res` is makeXRInput().update(); `sources` the raw
   * list (for the right hand's pose); `ctx` has the head and the placement.
   * Returns the stick deflection the page should drive with.
   */
  function xr(res, sources, ctx) {
    hands = sources.some(s => s.hand);
    // A reaction counting down: any pinch, trigger or grip cancels it, and does nothing else.
    if (talk.pending && res.taps.length) { cancelReaction(); res = { ...res, taps: [] }; }
    for (const tap of res.taps) {
      if (tap.ev === 'next') selectXR(nextIndex(sel, menu.length));
      else if (tap.ev === 'confirm') confirm();
      else if (tap.ev === 'do') {
        if (mode === 'drive') doItem(menu[sel]);
        else if (mode !== 'laser') doAt(floorOf(tap.ray || res.pointer || headRay(ctx), ctx.origin));
      }
    }
    if (mode === 'laser') {
      const h = res.held.find(x => x.handedness !== 'left' && x.ray);
      if (h) { st.laser.target = floorOf(h.ray, ctx.origin) || st.laser.target; st.laser.on = !!st.laser.target; }
      else if (st.laser.on) { st.laser.on = false; host.setDrive(null); }
    }
    if (mode === 'posehand') {
      const right = sources.find(s => s.handedness === 'right' && s.pos && s.quat) || null;
      const now = { yaw: ctx.headYaw, pitch: P.pitchOf(ctx.headQuat),
                    y: right ? right.pos[1] : null, roll: right ? P.rollOf(right.quat) : null };
      if (!st.hand || !st.hand.base) st.hand = { base: now, inputs: {}, q: null };
      const b = st.hand.base;
      const d = a => Math.atan2(Math.sin(a), Math.cos(a));
      setHandInputs({
        yaw: d(now.yaw - b.yaw), pitch: now.pitch - b.pitch,
        lift: now.y !== null && b.y !== null ? now.y - b.y : 0,
        roll: now.roll !== null && b.roll !== null ? d(now.roll - b.roll) : 0,
      });
    }
    // A pinch is a pointer in these modes, not a stick.
    const pinchIsPointer = mode === 'laser' || mode === 'posehand';
    return { stick: pinchIsPointer && res.from === 'pinch' ? [0, 0] : res.stick };
  }
  const headRay = ctx => ctx.headQuat ? { o: ctx.headPos, d: P.forwardOf(ctx.headQuat) } : null;

  function xrCaption(status) {
    const first = status || recent() || P.stateWords(state, host.doing());
    // Help still leads with what the duck is doing: the captions never stop.
    if (mode === 'help') return [first, ...P.cheatSheet(hands)];
    // A reaction counting down: the words it heard stay up until it runs or is cancelled.
    if (talk.pending) return [first, talk.pending.said || `Mode: ${P.modeById(mode).label}`, 'Pinch, trigger or grip: cancel'];
    const item = menu[sel];
    const second = mode === 'drive'
      ? (item ? `Selected: ${item.label}${item.kind === 'pose' ? ' (your pose)' : ''}` : 'Nothing selected')
      : `Mode: ${P.modeById(mode).label}`;
    return [first, second, P.xrHint(mode, hands)];
  }

  // ── the page ──────────────────────────────────────────────────────────────
  function attachCanvas(canvas, floorAt) {
    let drag = null;
    const at = e => { const r = canvas.getBoundingClientRect(); return floorAt(e.clientX - r.left, e.clientY - r.top); };
    canvas.addEventListener('pointerdown', e => {
      if (mode === 'drive' || mode === 'help' || e.button > 0) return;
      if (mode === 'posehand') { drag = { x: e.clientX, y: e.clientY, shift: e.shiftKey, base: { ...(st.hand?.inputs || {}) } }; return; }
      const pt = at(e);
      if (mode === 'laser') { drag = { laser: true }; if (pt) doAt(pt); return; }
      doAt(pt);
    });
    canvas.addEventListener('pointermove', e => {
      if (!drag) return;
      if (drag.laser) { const pt = at(e); if (pt) st.laser.target = pt; return; }
      const dx = (e.clientX - drag.x) / 200, dy = (e.clientY - drag.y) / 200;
      const b = drag.base;
      setHandInputs(drag.shift
        ? { lift: (b.lift || 0) - dy * 0.15, roll: (b.roll || 0) + dx }
        : { yaw: (b.yaw || 0) - dx, pitch: (b.pitch || 0) - dy });
    });
    const up = () => {
      if (drag && drag.laser) { st.laser.on = false; host.setDrive(null); }
      drag = null;
    };
    for (const ev of ['pointerup', 'pointercancel', 'pointerleave']) canvas.addEventListener(ev, up);
  }

  buildXRMenu();
  return {
    get mode() { return mode; }, setMode, doAt, confirm, clear, planMotion, setHandInputs,
    update, gate, marks, ghostData, xr, xrCaption, buildXRMenu, startXR, endXR, attachCanvas, stopAll,
    get captions() { return captionLog.slice(); },
    hasGhost: () => !!ghostData(performance.now()),
    gotoState: () => host.gotoState(),
    ballPos: () => host.ballPos(),
    get lastCaption() { return lastCaption.text; },
    get state() { return state; },
    get menu() { return menu.map(m => m.label); },
    get selected() { return menu[sel] ? menu[sel].label : null; },
    confirmLabel: () => talk.pending ? 'Cancel' : P.confirmLabel(mode, { planned: !!st.plan, closed: mode === 'safe' ? st.safe.closed : st.race.closed }),
    hear, cancelReaction, setLevel, listenOnce,
    get level() { return talk.level; },
    get reacting() { return talk.pending ? { reaction: talk.pending.pick.reaction, left: talk.pending.left } : null; },
    setUseModel(v) { talk.useModel = !!v; },
    snapshot: () => JSON.parse(JSON.stringify({ mode, spot: st.spot, plan: st.plan && { kind: st.plan.kind, to: st.plan.to },
      safe: st.safe, laser: st.laser, race: { gates: st.race.gates, closed: st.race.closed,
        lap: st.race.game?.lap ?? 0, next: st.race.game?.next ?? null }, hand: st.hand && st.hand.q })),
  };
}
