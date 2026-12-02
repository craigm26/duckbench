// Studio in the browser: pose the duck, keep poses, make motions from them.
//
// The browser half of Microduck Studio's pose library (duck-studio build 103).
// A pose kept here is the iPhone app's `duck-pose/1` file, byte for byte in
// shape: angles in radians, keyed by joint NAME, the mouth at its rest angle.
// A motion made here downloads as `duck-intent/2`, which the iPhone app opens.
//
// Nothing here simulates or draws. sim.js owns the physics and the picture and
// exposes a small surface on `window.__studio`; this file is the panel, the
// handles over the picture, the keyboard, and the files.

import { poseAt } from './intent.mjs';
import * as chat from './chat.mjs';

const STORE = 'studio.poses.v1';
const DEG = 180 / Math.PI;
const POSE_FORMAT = 'duck-pose/1';
const INTENT_FORMAT = 'duck-intent/2';

// Plain names, the same words the iPhone app's chat uses (MotionProposal.jointVocabulary).
const WORDS = {
  left_hip_yaw: 'left hip swing', left_hip_roll: 'left hip lean', left_hip_pitch: 'left hip',
  left_knee: 'left knee', left_ankle: 'left ankle',
  neck_pitch: 'neck', head_pitch: 'head nod', head_yaw: 'head turn', head_roll: 'head tilt',
  right_hip_yaw: 'right hip swing', right_hip_roll: 'right hip lean', right_hip_pitch: 'right hip',
  right_knee: 'right knee', right_ankle: 'right ankle', mouth: 'beak',
};

const $ = id => document.getElementById(id);
let api, NAMES, HOME, LO, HI;
let poses = [];          // duck-pose/1 objects, newest first
let q = null;            // the pose being built, 14 radians
let joint = 2;           // selected policy joint
let undo = [];
let editingId = null;    // a kept pose opened for editing
let motion = [];         // pose ids, in order

// ── storage ───────────────────────────────────────────────────────────────
function load() {
  try { poses = JSON.parse(localStorage.getItem(STORE) || '[]').filter(p => p && p.format === POSE_FORMAT); }
  catch { poses = []; }
}
function save() {
  try { localStorage.setItem(STORE, JSON.stringify(poses)); }
  catch { note('This browser would not save the poses. Download them as files to keep them.'); }
}

// ── the pose file ─────────────────────────────────────────────────────────
function clamp(v, k) { return Math.min(Math.max(v, LO[k]), HI[k]); }
function toFile(name, about, q14, source = { kind: 'posed' }, id = null) {
  const angles = {};
  const all = api.allNames(), allHome = api.allHome();
  all.forEach((n, i) => { angles[n] = allHome[i]; });
  NAMES.forEach((n, k) => { angles[n] = q14[k]; });
  return {
    format: POSE_FORMAT, id: id || crypto.randomUUID().toUpperCase(),
    name, about, units: 'radians', angles,
    madeAt: Date.now() / 1000, source,
  };
}
function fromFile(p) { return NAMES.map((n, k) => clamp(typeof p.angles[n] === 'number' ? p.angles[n] : HOME[k], k)); }
function readPose(text) {
  const p = JSON.parse(text);
  if (!p || p.format !== POSE_FORMAT) throw new Error('not a duck-pose/1 file');
  if (typeof p.name !== 'string' || typeof p.angles !== 'object') throw new Error('the file has no name or angles');
  const known = new Set(api.allNames());
  for (const n of Object.keys(p.angles)) if (!known.has(n)) throw new Error(`"${n}" is not a joint this robot has`);
  return { ...p, id: p.id || crypto.randomUUID().toUpperCase(), about: p.about || '' };
}
function norm(s) { return s.toLowerCase().replace(/[_-]/g, ' ').replace(/\s+/g, ' ').trim(); }
function uniqueName(base, exceptId = null) {
  const root = base.trim() || 'Pose';
  const taken = new Set(poses.filter(p => p.id !== exceptId).map(p => norm(p.name)));
  if (!taken.has(norm(root))) return root;
  let n = 2;
  while (taken.has(norm(`${root} ${n}`))) n++;
  return `${root} ${n}`;
}
function download(name, obj) {
  const blob = new Blob([JSON.stringify(obj, null, 2)], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name.replace(/[\/\\:\u0000]/g, '-');
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ── making poses from poses ───────────────────────────────────────────────
function mirrored(src) {
  const out = src.slice();
  for (let i = 0; i < 5; i++) { out[i] = -src[9 + i]; out[9 + i] = -src[i]; }
  out[7] = -src[7]; out[8] = -src[8];
  return out.map(clamp);
}
function summary(q14) {
  const moved = NAMES.map((n, k) => [WORDS[n] || n, Math.round((q14[k] - HOME[k]) * DEG)])
    .filter(([, d]) => Math.abs(d) >= 2).map(([w, d]) => `${w} ${d > 0 ? '+' : ''}${d}°`);
  return moved.length ? moved.join(', ') : 'standing';
}

// ── posing ────────────────────────────────────────────────────────────────
async function startPosing(from = null, id = null) {
  if (api.isPlaying()) { note('Wait for the motion to finish.'); return; }
  editingId = id;
  q = (from || HOME).slice();
  undo = [];
  note('Standing the duck up…');
  await api.startPosing(q);
  note('');
  $('poseEditor').hidden = false;
  $('poseStart').hidden = true;
  $('poseDone').hidden = false;
  $('poseKeep').textContent = id ? 'save changes' : 'keep it as a pose';
  if (!id) { $('poseName').value = uniqueName(`Pose ${poses.length + 1}`); $('poseAbout').value = ''; }
  paintJoint();
}
function stopPosing() {
  api.stopPosing();
  q = null; editingId = null;
  $('poseEditor').hidden = true;
  $('poseStart').hidden = false;
  $('poseDone').hidden = true;
  handles.replaceChildren();
}
function setJointAngle(k, rad, remember = true) {
  if (!q) return;
  if (remember) { undo.push(q.slice()); if (undo.length > 200) undo.shift(); }
  q[k] = clamp(rad, k);
  api.setPose(q);
  paintJoint();
}
function paintJoint() {
  if (!q) return;
  const k = joint;
  $('poseJoint').value = String(k);
  const lo = Math.round((LO[k] - HOME[k]) * DEG), hi = Math.round((HI[k] - HOME[k]) * DEG);
  const deg = Math.round((q[k] - HOME[k]) * DEG);
  const slider = $('poseAngle');
  slider.min = lo; slider.max = hi; slider.value = deg;
  $('poseNum').min = lo; $('poseNum').max = hi;
  if (document.activeElement !== $('poseNum')) $('poseNum').value = deg;
  $('poseSummary').textContent = summary(q);
}

// ── handles over the picture ──────────────────────────────────────────────
const handles = document.createElement('div');
handles.className = 'studio-handles';
let drag = null;
function placeHandles() {
  if (!q) return;
  const anchors = api.anchors();
  if (handles.childElementCount !== anchors.length) {
    handles.replaceChildren(...anchors.map((_, k) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = 'studio-handle';
      b.title = WORDS[NAMES[k]] || NAMES[k];
      b.setAttribute('aria-label', `Select ${b.title}`);
      b.addEventListener('pointerdown', e => {
        e.preventDefault(); e.stopPropagation();
        joint = k; paintJoint();
        b.setPointerCapture(e.pointerId);
        drag = { k, y: e.clientY, start: q[k], pushed: false };
      });
      b.addEventListener('pointermove', e => {
        if (!drag || drag.k !== k) return;
        // Up raises the angle: half a degree a pixel, a tenth with Shift for fine work.
        const per = (e.shiftKey ? 0.1 : 0.5) / DEG;
        if (!drag.pushed) { undo.push(q.slice()); drag.pushed = true; }
        setJointAngle(k, drag.start + (drag.y - e.clientY) * per, false);
      });
      const end = () => { drag = null; };
      b.addEventListener('pointerup', end);
      b.addEventListener('pointercancel', end);
      return b;
    }));
  }
  anchors.forEach((a, k) => {
    const b = handles.children[k];
    if (!a) { b.hidden = true; return; }
    b.hidden = false;
    b.style.transform = `translate(${a.x}px, ${a.y}px)`;
    b.classList.toggle('on', k === joint);
  });
}

// ── the kept poses ────────────────────────────────────────────────────────
function keep() {
  if (!q) return;
  const name = uniqueName($('poseName').value, editingId);
  const about = $('poseAbout').value.trim();
  if (editingId) {
    const i = poses.findIndex(p => p.id === editingId);
    if (i >= 0) poses[i] = { ...toFile(name, about, q, poses[i].source, editingId), madeAt: poses[i].madeAt };
  } else {
    poses.unshift(toFile(name, about, q));
  }
  save(); paintList();
  note(`Kept as the pose "${name}". It is in the list below; add it to a motion with +.`);
  stopPosing();
}
function paintList() {
  const list = $('poseList');
  list.replaceChildren();
  if (!poses.length) {
    const li = document.createElement('li');
    li.className = 'studio-empty';
    li.textContent = 'No poses yet. Choose "pose the duck", move the joints, then keep it.';
    list.appendChild(li);
  }
  for (const p of poses) {
    const li = document.createElement('li');
    li.className = 'studio-pose';
    const text = document.createElement('div');
    const b = document.createElement('b'); b.textContent = p.name;
    const s = document.createElement('span'); s.textContent = p.about || summary(fromFile(p));
    text.append(b, s);
    const bar = document.createElement('div');
    bar.className = 'seq-bar';
    const btn = (label, title, fn) => {
      const x = document.createElement('button');
      x.className = 'mini'; x.textContent = label; x.title = title; x.setAttribute('aria-label', `${title}: ${p.name}`);
      x.addEventListener('click', fn); bar.appendChild(x);
    };
    btn('+', 'Add to the motion', () => { motion.push(p.id); paintMotion(); });
    btn('edit', 'Open and change', () => startPosing(fromFile(p), p.id));
    btn('mirror', 'Keep a mirrored copy', () => {
      const m = toFile(uniqueName(`${p.name} mirrored`), p.about, mirrored(fromFile(p)),
                       { kind: 'derived', how: `mirror of ${p.name}` });
      poses.unshift(m); save(); paintList();
    });
    btn('file', 'Download the .duckpose file', () => download(`${p.name}.duckpose`, p));
    btn('×', 'Delete', () => {
      poses = poses.filter(x => x.id !== p.id);
      motion = motion.filter(id => id !== p.id);
      save(); paintList(); paintMotion();
    });
    li.append(text, bar);
    list.appendChild(li);
  }
  $('motionCard').hidden = !poses.length;
}

// ── motions from poses ────────────────────────────────────────────────────
function paintMotion() {
  const list = $('motionList');
  list.replaceChildren();
  motion.forEach((id, i) => {
    const p = poses.find(x => x.id === id);
    if (!p) return;
    const li = document.createElement('li');
    li.textContent = `${i + 1}. ${p.name}`;
    const x = document.createElement('button');
    x.className = 'mini'; x.textContent = '×'; x.setAttribute('aria-label', `Remove ${p.name} from the motion`);
    x.addEventListener('click', () => { motion.splice(i, 1); paintMotion(); });
    li.appendChild(x);
    list.appendChild(li);
  });
  const empty = !motion.length;
  $('motionEmpty').hidden = !empty;
  $('motionRun').disabled = empty;
  $('motionSave').disabled = empty;
}
/** Standing, through each pose in order, back to standing: PoseLibrary.motion's shape. */
function track() {
  const move = Math.max(+$('motionMove').value || 0.8, 0.2);
  const hold = Math.max(+$('motionHold').value || 0, 0);
  const frames = [];
  let t = 0;
  for (const id of motion) {
    const p = poses.find(x => x.id === id);
    if (!p) continue;
    const pose = fromFile(p);
    t += move; frames.push({ t, pose });
    if (hold > 0.01) { t += hold; frames.push({ t, pose }); }
  }
  t += 0.6; frames.push({ t, pose: HOME.slice() });
  return frames;
}
async function run() {
  if (q) stopPosing();
  const ok = await api.play(track(), 1);
  note(ok ? 'Running on the practice duck. The motion rides the standing policy, so deep leg poses come out shallower than you built them.'
          : 'The duck is busy. Try again when it has finished.');
}
function saveMotion(frames = track(), name = null, made = null) {
  const end = frames[frames.length - 1].t;
  const hz = 50;
  const out = [];
  for (let i = 0; i <= Math.round(end * hz); i++) {
    out.push(poseAt(frames, i / hz, HOME).map(v => +v.toFixed(5)));
  }
  const names = made || motion.map(id => (poses.find(x => x.id === id) || {}).name).filter(Boolean);
  name = name || $('motionName').value.trim() || 'From poses';
  download(`${name}.duckintent`, {
    format: INTENT_FORMAT, name, hz, frames: out,
    netYaw: 0, loops: false, startsFrom: 'standing', endsIn: 'standing',
    policy: 'BEST_alpha_stand.onnx', authored: true,
    note: made ? `Drafted in the browser chat${names.length ? ` from saved poses: ${names.join(', ')}` : ''}. Starts and ends standing.`
               : `Made from saved poses in the browser: ${names.join(', ')}. Starts and ends standing.`,
  });
}

// ── files in ──────────────────────────────────────────────────────────────
async function openFiles(files) {
  let added = 0;
  for (const f of files) {
    try {
      const p = readPose(await f.text());
      p.name = uniqueName(p.name, p.id);
      poses = [p, ...poses.filter(x => x.id !== p.id)];
      added++;
    } catch (err) {
      note(`${f.name}: ${err.message}`);
    }
  }
  if (added) { save(); paintList(); note(`Opened ${added} pose${added === 1 ? '' : 's'}.`); }
}

// ── keys ──────────────────────────────────────────────────────────────────
function typing(e) {
  const t = e.target;
  return t && (t.isContentEditable || /^(INPUT|TEXTAREA|SELECT)$/.test(t.tagName));
}
window.addEventListener('keydown', e => {
  if (!q || typing(e)) return;
  const step = (e.shiftKey ? 5 : 1) / DEG;
  if (e.key === 'ArrowUp') setJointAngle(joint, q[joint] + step);
  else if (e.key === 'ArrowDown') setJointAngle(joint, q[joint] - step);
  else if (e.key === 'ArrowRight' || e.key === ']') { joint = (joint + 1) % 14; paintJoint(); }
  else if (e.key === 'ArrowLeft' || e.key === '[') { joint = (joint + 13) % 14; paintJoint(); }
  else if ((e.key === 'z' || e.key === 'Z') && (e.ctrlKey || e.metaKey)) { if (undo.length) { q = undo.pop(); api.setPose(q); paintJoint(); } }
  else if (e.key === 'm' || e.key === 'M') { undo.push(q.slice()); q = mirrored(q); api.setPose(q); paintJoint(); }
  else if (e.key === 'Escape') stopPosing();
  else if (e.key === 'Enter') keep();
  else return;
  e.preventDefault();
  e.stopImmediatePropagation();
}, true);


// ── chat ──────────────────────────────────────────────────────────────────
// One sentence in, a motion or a pose out. The model only proposes; chat.mjs
// resolves it against the real joints and travel, the same rules as the phone.
const CHAT = 'studio.chat.v1';
let history = [];          // the conversation the model sees, short
let drafted = null;        // the last thing the chat made, waiting for a button
function chatSettings() {
  try { return JSON.parse(localStorage.getItem(CHAT) || '{}'); } catch { return {}; }
}
function saveChatSettings() {
  const s = { provider: $('chatProvider').value, model: $('chatModel').value.trim(),
              url: $('chatUrl').value.trim(), key: $('chatRemember').checked ? $('chatKey').value.trim() : '',
              remember: $('chatRemember').checked };
  try { localStorage.setItem(CHAT, JSON.stringify(s)); } catch {}
}
function paintProvider() {
  const p = chat.PROVIDERS[$('chatProvider').value];
  $('chatModel').placeholder = p.model;
  $('chatUrl').placeholder = p.url;
  $('chatKeyRow').hidden = !p.key;
  $('chatHint').textContent = p.key
    ? 'Your key goes from this browser straight to the provider. It is kept only if you tick "remember".'
    : `Runs on your own computer. Start Ollama with OLLAMA_ORIGINS=${location.origin} so this page may talk to it.`;
}
function robot() { return { names: NAMES, home: HOME, lo: LO, hi: HI }; }
function say(who, text, actions = []) {
  const li = document.createElement('li');
  li.className = `chat-${who}`;
  const p = document.createElement('p'); p.textContent = text; li.appendChild(p);
  if (actions.length) {
    const bar = document.createElement('div'); bar.className = 'seq-bar';
    for (const [label, fn] of actions) {
      const b = document.createElement('button'); b.className = 'mini'; b.textContent = label;
      b.addEventListener('click', fn); bar.appendChild(b);
    }
    li.appendChild(bar);
  }
  $('chatLog').appendChild(li);
  li.scrollIntoView({ block: 'nearest' });
  return li;
}
async function send() {
  const text = $('chatInput').value.trim();
  if (!text) return;
  $('chatInput').value = '';
  say('you', text);
  const s = { provider: $('chatProvider').value, model: $('chatModel').value.trim(),
              url: $('chatUrl').value.trim(), key: $('chatKey').value.trim() };
  saveChatSettings();
  const wait = say('duck', 'Thinking…');
  $('chatSend').disabled = true;
  history.push({ role: 'user', content: text });
  history = history.slice(-8);
  try {
    const system = chat.instructions(robot(), poses, p => summary(fromFile(p)));
    const reply = await chat.ask(s, system, history);
    history.push({ role: 'assistant', content: reply });
    wait.remove();
    show(chat.parse(reply));
  } catch (err) {
    wait.remove();
    history.pop();
    say('duck', err.message);
  } finally {
    $('chatSend').disabled = false;
  }
}
function show(proposal) {
  if (proposal.kind === 'pose') {
    const r = chat.resolvePose(proposal, poses, robot(), fromFile);
    drafted = r;
    const extra = r.beak ? ' The practice duck has no beak motor, so the beak was left out.' : '';
    say('duck', `A pose, "${r.name}": ${summary(r.q)}.${r.from ? ` Starts from "${r.from}".` : ''}${extra}`, [
      ['keep it as a pose', () => {
        const name = uniqueName(r.name);
        poses.unshift(toFile(name, r.about, r.q, { kind: 'derived', how: 'drafted in the chat' }));
        save(); paintList();
        note(`Kept as the pose "${name}".`);
      }],
      ['show me', () => startPosing(r.q)],
    ]);
    return;
  }
  const m = chat.resolveMotion(proposal, poses, robot(), fromFile);
  drafted = m;
  const end = m.frames[m.frames.length - 1].t;
  const uses = m.poses.length ? ` Uses your poses: ${m.poses.join(', ')}.` : '';
  const extra = m.beak ? ' The practice duck has no beak motor, so the beak was left out.' : '';
  const li = say('duck', `A motion, "${m.name}": ${m.frames.length} keyframes over ${end.toFixed(1)} s.${uses}${extra}`, [
    ['run on the practice duck', async () => {
      if (q) stopPosing();
      const ok = await api.play(m.frames, 1);
      note(ok ? `Running "${m.name}". It rides the standing policy, so deep leg moves come out shallower.` : 'The duck is busy. Try again when it has finished.');
    }],
    ['download .duckintent', () => saveMotion(m.frames, m.name, m.poses)],
    ['keep each keyframe as a pose', () => {
      let n = 0;
      m.frames.forEach((f, i) => {
        if (f.pose.every((v, k) => Math.abs(v - HOME[k]) < 1e-6)) return;
        poses.unshift(toFile(uniqueName(`${m.name} ${++n}`), `keyframe ${i + 1} of ${m.name}`, f.pose,
                             { kind: 'motionFrame', how: `frame at ${f.t.toFixed(2)} s of ${m.name}` }));
      });
      save(); paintList();
      note(n ? `Kept ${n} pose${n === 1 ? '' : 's'} from "${m.name}".` : 'Every keyframe was standing, so there was nothing to keep.');
    }],
  ]);
  li.dataset.frames = String(m.frames.length);
}
function initChat() {
  const sel = $('chatProvider');
  for (const [id, p] of Object.entries(chat.PROVIDERS)) {
    const o = document.createElement('option'); o.value = id; o.textContent = p.label; sel.appendChild(o);
  }
  const s = chatSettings();
  if (s.provider && chat.PROVIDERS[s.provider]) sel.value = s.provider;
  $('chatModel').value = s.model || '';
  $('chatUrl').value = s.url || '';
  $('chatKey').value = s.key || '';
  $('chatRemember').checked = !!s.remember;
  sel.addEventListener('change', () => { paintProvider(); saveChatSettings(); });
  $('chatRemember').addEventListener('change', saveChatSettings);
  $('chatSend').addEventListener('click', send);
  $('chatInput').addEventListener('keydown', e => {
    if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); send(); }
  });
  paintProvider();
}

function note(text) { $('studioNote').textContent = text; }

// ── start ─────────────────────────────────────────────────────────────────
function init() {
  api = window.__studio;
  NAMES = api.names(); HOME = api.home();
  ({ lo: LO, hi: HI } = api.ranges());
  const sel = $('poseJoint');
  NAMES.forEach((n, k) => { const o = document.createElement('option'); o.value = String(k); o.textContent = WORDS[n] || n; sel.appendChild(o); });
  sel.addEventListener('change', () => { joint = +sel.value; paintJoint(); });
  $('poseAngle').addEventListener('input', e => setJointAngle(joint, HOME[joint] + (+e.target.value) / DEG));
  $('poseNum').addEventListener('change', e => setJointAngle(joint, HOME[joint] + (+e.target.value) / DEG));
  $('poseStart').addEventListener('click', () => startPosing());
  $('poseDone').addEventListener('click', stopPosing);
  $('poseKeep').addEventListener('click', keep);
  $('poseMirror').addEventListener('click', () => { if (q) { undo.push(q.slice()); q = mirrored(q); api.setPose(q); paintJoint(); } });
  $('poseUndo').addEventListener('click', () => { if (q && undo.length) { q = undo.pop(); api.setPose(q); paintJoint(); } });
  $('poseStand').addEventListener('click', () => { if (q) { undo.push(q.slice()); q = HOME.slice(); api.setPose(q); paintJoint(); } });
  $('poseOpen').addEventListener('change', e => { openFiles([...e.target.files]); e.target.value = ''; });
  $('motionRun').addEventListener('click', run);
  $('motionSave').addEventListener('click', () => saveMotion());
  $('motionClear').addEventListener('click', () => { motion = []; paintMotion(); });
  $('view').parentElement.appendChild(handles);
  load(); paintList(); paintMotion(); initChat();
  // A pose kept somewhere else on the page (the play modes' "Pose with your
  // hands") lands in the same storage; this picks it up.
  window.addEventListener('studio-poses-changed', () => { load(); paintList(); });
  // The play modes' "Plan, then Go" can ghost the motion being built here.
  window.__studioMotion = () => (motion.length ? track() : null);
  $('studioCard').hidden = false;
  (function frame() { placeHandles(); requestAnimationFrame(frame); })();
}
if (window.__studio && window.__studio.ready) init();
else window.addEventListener('studio-ready', init, { once: true });
