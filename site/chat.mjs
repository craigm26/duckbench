// The Studio chat, without the page: what the model is told, how its answer
// is read, and how the answer becomes a motion or a pose.
//
// THE BROWSER HALF OF duck-studio's ChatDraft + MotionProposal + PoseLibrary.
// The words a model is offered, the JSON shape, and the resolving rules (plain
// joint names, mirrored pair words, clamping to the real travel, start and end
// standing, a saved pose as a key's base) are the iPhone app's, so a sentence
// that works on the phone works here. Nothing in this file touches the DOM or
// the network except `ask`, which is the one call that leaves the page.

const DEG = 180 / Math.PI;

// MotionProposal.jointVocabulary, same order, same words.
export const VOCAB = [
  ['neck', 'neck_pitch'], ['head nod', 'head_pitch'], ['head turn', 'head_yaw'],
  ['head tilt', 'head_roll'], ['beak', 'mouth'],
  ['left hip swing', 'left_hip_yaw'], ['left hip lean', 'left_hip_roll'],
  ['left hip', 'left_hip_pitch'], ['left knee', 'left_knee'], ['left ankle', 'left_ankle'],
  ['right hip swing', 'right_hip_yaw'], ['right hip lean', 'right_hip_roll'],
  ['right hip', 'right_hip_pitch'], ['right knee', 'right_knee'], ['right ankle', 'right_ankle'],
];
const SYNONYMS = {
  mouth: 'mouth', jaw: 'mouth', mouthopen: 'mouth', 'mouth open': 'mouth',
  'neck pitch': 'neck_pitch', 'head pitch': 'head_pitch', 'head yaw': 'head_yaw',
  'head roll': 'head_roll', head: 'head_pitch',
  'left hip pitch': 'left_hip_pitch', 'left hip yaw': 'left_hip_yaw', 'left hip roll': 'left_hip_roll',
  'right hip pitch': 'right_hip_pitch', 'right hip yaw': 'right_hip_yaw', 'right hip roll': 'right_hip_roll',
};
const PAIRS = {
  knees: [['left_knee', 1], ['right_knee', -1]],
  hips: [['left_hip_pitch', 1], ['right_hip_pitch', -1]],
  ankles: [['left_ankle', 1], ['right_ankle', -1]],
  legs: [['left_hip_pitch', 1], ['right_hip_pitch', -1], ['left_knee', 1], ['right_knee', -1]],
};
for (const k of Object.keys(PAIRS)) PAIRS[`both ${k}`] = PAIRS[k];

export function normalised(raw) {
  let w = String(raw ?? '').toLowerCase();
  const p = w.indexOf('(');
  if (p > 0) w = w.slice(0, p);
  return w.replace(/[_-]/g, ' ').replace(/\s+/g, ' ').trim();
}

/** [[wireName, degrees], ...] for one move, or null for a word nobody knows. */
export function expand(joint, degrees) {
  const w = normalised(joint);
  const hit = VOCAB.find(([word, wire]) => word === w || wire === w.replace(/ /g, '_'));
  if (hit) return [[hit[1], degrees]];
  if (SYNONYMS[w]) return [[SYNONYMS[w], degrees]];
  if (PAIRS[w]) return PAIRS[w].map(([j, s]) => [j, degrees * s]);
  return null;
}

function editDistance(a, b) {
  const row = Array.from({ length: b.length + 1 }, (_, i) => i);
  for (let i = 0; i < a.length; i++) {
    let prev = row[0]; row[0] = i + 1;
    for (let j = 0; j < b.length; j++) {
      const sub = prev + (a[i] === b[j] ? 0 : 1);
      prev = row[j + 1];
      row[j + 1] = Math.min(row[j + 1] + 1, row[j] + 1, sub);
    }
  }
  return row[b.length];
}

/** The nearest joint word, or null: a wrong hint is worse than none. */
export function closestJoint(word) {
  const w = normalised(word);
  if (!w) return null;
  const tokens = w.split(' ');
  const near = (a, b) => a === b || (Math.min(a.length, b.length) >= 3 && (a.startsWith(b) || b.startsWith(a)));
  const scored = VOCAB.map(([cand]) => {
    const parts = cand.split(' ');
    return [cand, tokens.filter(t => parts.some(p => near(p, t))).length];
  }).filter(([, m]) => m > 0).sort((a, b) => b[1] - a[1] || a[0].length - b[0].length);
  if (scored.length) return scored[0][0];
  const best = VOCAB.map(([c]) => c).sort((a, b) => editDistance(a, w) - editDistance(b, w))[0];
  return editDistance(best, w) <= Math.max(2, Math.floor(w.length / 3)) ? best : null;
}

const pnorm = s => String(s ?? '').toLowerCase().replace(/[_-]/g, ' ').replace(/\s+/g, ' ').trim();
export function findPose(name, poses) { return poses.find(p => pnorm(p.name) === pnorm(name)) || null; }
export function closestPose(name, poses) {
  const n = pnorm(name);
  if (!n || !poses.length) return null;
  const sub = poses.find(p => pnorm(p.name).includes(n) || n.includes(pnorm(p.name)));
  if (sub) return sub.name;
  const best = poses.slice().sort((a, b) => editDistance(pnorm(a.name), n) - editDistance(pnorm(b.name), n))[0];
  return editDistance(pnorm(best.name), n) <= Math.max(2, Math.floor(n.length / 3)) ? best.name : null;
}

// ── what the model is told ────────────────────────────────────────────────
/**
 * `robot`: { names[14], home[14], lo[14], hi[14] } for the policy joints, wire names.
 * `poses`: duck-pose/1 objects, newest first. At most 24 are offered, like the phone.
 */
export function instructions(robot, poses, summarise) {
  const joints = VOCAB.map(([word, wire]) => {
    if (wire === 'mouth') return 'beak (0° resting to 30° wide open)';
    const k = robot.names.indexOf(wire);
    const lo = Math.round((robot.lo[k] - robot.home[k]) * DEG);
    const hi = Math.round((robot.hi[k] - robot.home[k]) * DEG);
    return `${word} (${lo}° to ${hi}°)`;
  }).join(', ');
  const offered = poses.slice(0, 24);
  const library = offered.length ? `

The person has saved these poses. Prefer them: a keyframe may name one in its "pose" field, and the robot takes that whole pose. Any moves on the same keyframe are then offsets from the pose, not from standing. Use a name exactly as written; never invent a pose name.
${offered.map(p => `- ${p.name}${p.about ? ` (${p.about})` : ''}: ${summarise(p)}`).join('\n')}` : '';
  const poseField = offered.length ? `"pose":"${offered[0].name}",` : '';
  return `You draft short motions for a 25 cm duck robot as keyframes, and you can also keep a new pose.

Joints you may move, each with its travel in degrees from the standing pose:
${joints}.
Use exactly these joint names. "beak" is the mouth: 0 is its resting, closed position and 30 is wide open; never go below 0. Signs: positive neck and head nod bow the beak toward the floor, positive head turn looks to the duck's own left, positive head tilt leans its head to the right. Pair words move both sides together, mirrored: ${Object.keys(PAIRS).sort().join(', ')}. A keyframe's separate mouthOpen field (0 closed to 1 open) may be used instead of a beak move; leave it 0 when the beak stays shut.

Use 2 to 6 keyframes over 1 to 4 seconds, angles well inside the travel, and finish with everything back at 0 so the robot returns to standing. Degrees are offsets from standing, not absolutes.${library}

If the person asks you to save, keep or make a POSE (one still position, not a movement), answer with "kind":"pose" instead: a name, what it is for, an optional saved pose to start from, and the moves.

Answer with JSON and nothing else. No explanation, no markdown fence.
For a motion, exactly this shape${offered.length ? ' ("pose" is optional; leave it out for standing)' : ''}:
{"kind":"motion","name":"Short name","keys":[{"atSeconds":0.8,${poseField}"mouthOpen":0.0,"moves":[{"joint":"neck","degrees":10}]}]}
For a pose, exactly this shape:
{"kind":"pose","name":"Short name","about":"what it is for","from":"","moves":[{"joint":"neck","degrees":10}]}`;
}

// ── reading the answer ────────────────────────────────────────────────────
const num = v => (typeof v === 'number' ? v : typeof v === 'string' && v.trim() !== '' && !isNaN(+v) ? +v : null);

/** The first JSON object in the reply: models wrap it in fences or prose anyway. */
export function jsonIn(text) {
  const s = String(text ?? '');
  try { return JSON.parse(s); } catch {}
  const fence = s.match(/```(?:json)?\s*([\s\S]*?)```/);
  if (fence) { try { return JSON.parse(fence[1]); } catch {} }
  const a = s.indexOf('{'), b = s.lastIndexOf('}');
  if (a >= 0 && b > a) { try { return JSON.parse(s.slice(a, b + 1)); } catch {} }
  throw new Error('The model did not answer with JSON.');
}

function moves(raw) {
  return (Array.isArray(raw) ? raw : []).map(m => ({ joint: m && m.joint, degrees: num(m && m.degrees) }))
    .filter(m => typeof m.joint === 'string' && m.degrees !== null);
}

export function parse(text) {
  const top = jsonIn(text);
  if (!top || typeof top !== 'object') throw new Error('The model did not answer with JSON.');
  const kind = top.kind === 'pose' || (!top.keys && (top.moves || top.from)) ? 'pose' : 'motion';
  if (typeof top.name !== 'string') throw new Error('The model left out name.');
  if (kind === 'pose') {
    return { kind, name: top.name, about: typeof top.about === 'string' ? top.about : '',
             from: typeof top.from === 'string' && top.from.trim() ? top.from.trim() : null, moves: moves(top.moves) };
  }
  if (!Array.isArray(top.keys)) throw new Error('The model left out keys.');
  const keys = top.keys.map(k => {
    const at = num(k && k.atSeconds);
    if (at === null) throw new Error('The model left out atSeconds.');
    const pose = typeof k.pose === 'string' && k.pose.trim() ? k.pose.trim() : null;
    return { atSeconds: at, pose, mouthOpen: num(k.mouthOpen) || 0, moves: moves(k.moves) };
  });
  return { kind, name: top.name, keys };
}

// ── turning it into angles ────────────────────────────────────────────────
/**
 * Moves applied to a base pose, clamped to the joints' real travel. The beak
 * is not a policy joint, so a beak move is counted and left out: the practice
 * duck has no beak motor to drive.
 */
function apply(base, list, robot) {
  const q = base.slice();
  let beak = 0;
  for (const m of list) {
    if (!normalised(m.joint)) continue;           // a blank joint is "nothing moves"
    const targets = expand(m.joint, m.degrees);
    if (!targets) {
      const c = closestJoint(m.joint);
      throw new Error(`"${m.joint}" is not a joint this robot has.` +
        (c ? ` The nearest name is "${c}".` : ` The joints are: ${VOCAB.map(v => v[0]).join(', ')}.`));
    }
    for (const [wire, deg] of targets) {
      const k = robot.names.indexOf(wire);
      if (k < 0) { beak++; continue; }
      q[k] = Math.min(Math.max(base[k] + deg / DEG, robot.lo[k]), robot.hi[k]);
    }
  }
  return { q, beak };
}

function base(name, poses, robot, fromFile) {
  if (!name) return robot.home.slice();
  const p = findPose(name, poses);
  if (!p) {
    const c = closestPose(name, poses);
    throw new Error(`There is no saved pose called "${name}".${c ? ` The nearest saved pose is "${c}".` : ''}`);
  }
  return fromFile(p);
}

/** A motion proposal as a track [{t, pose[14]}] that starts and ends standing. */
export function resolveMotion(proposal, poses, robot, fromFile) {
  if (!proposal.keys.length) throw new Error('The draft has no keyframes. One pose is a pose, not a motion.');
  const home = robot.home;
  const keys = proposal.keys.slice().sort((a, b) => a.atSeconds - b.atSeconds);
  const frames = [];
  let beak = 0;
  const used = new Set();
  if (keys[0].atSeconds > 0.05) frames.push({ t: 0, pose: home.slice() });
  for (const k of keys) {
    if (k.pose) used.add(findPose(k.pose, poses)?.name ?? k.pose);
    const r = apply(base(k.pose, poses, robot, fromFile), k.moves, robot);
    beak += r.beak + (k.mouthOpen > 0 ? 1 : 0);
    let t = Math.max(k.atSeconds, 0);
    if (frames.length && t <= frames[frames.length - 1].t) t = frames[frames.length - 1].t + 0.02;
    frames.push({ t, pose: r.q });
  }
  const isHome = q => q.every((v, i) => Math.abs(v - home[i]) < 1e-9);
  const last = frames[frames.length - 1];
  if (!isHome(last.pose)) frames.push({ t: last.t + 0.6, pose: home.slice() });
  if (frames.length === 1) frames.push({ t: frames[0].t + 0.5, pose: home.slice() });
  return { name: proposal.name || 'Drafted motion', frames, beak, poses: [...used] };
}

/** A pose proposal as 14 policy angles. */
export function resolvePose(proposal, poses, robot, fromFile) {
  const r = apply(base(proposal.from, poses, robot, fromFile), proposal.moves, robot);
  return { name: proposal.name || 'Pose', about: proposal.about || '', q: r.q, beak: r.beak, from: proposal.from };
}

// ── the one call that leaves the page ─────────────────────────────────────
export const PROVIDERS = {
  ollama: { label: 'Ollama on this computer', model: 'the first model Ollama has', url: 'http://localhost:11434', key: false },
  anthropic: { label: 'Claude (your API key)', model: 'claude-haiku-5-5', url: 'https://api.anthropic.com', key: true },
  openai: { label: 'OpenAI-compatible (your API key)', model: 'gpt-4.1-mini', url: 'https://api.openai.com/v1', key: true },
};

/**
 * Ask the chosen model. `settings`: { provider, model, url, key }.
 * The key goes straight from this browser to the provider; nothing else sees it.
 */
/** Ollama with no model named: use the first chat model it has pulled. */
async function firstOllamaModel(url, fetchImpl) {
  let tags;
  try { tags = await (await fetchImpl(`${url}/api/tags`)).json(); }
  catch { throw new Error(`Could not reach Ollama at ${url}. Start it with OLLAMA_ORIGINS=${globalThis.location?.origin || '*'} ollama serve, then try again.`); }
  const m = (tags.models || []).map(x => x.name).find(n => !/embed/i.test(n));
  if (!m) throw new Error('Ollama has no chat model yet. Pull one, for example: ollama pull gemma4:e4b');
  return m;
}

export async function ask(settings, system, history, fetchImpl = fetch) {
  const p = PROVIDERS[settings.provider];
  if (!p) throw new Error('Choose where the chat runs.');
  const url = (settings.url || p.url).replace(/\/+$/, '');
  let model = settings.model || p.model;
  if (settings.provider === 'ollama' && !settings.model) model = await firstOllamaModel(url, fetchImpl);
  if (p.key && !settings.key) throw new Error('Paste your API key first. It stays in this browser.');
  let res, body;
  try {
    if (settings.provider === 'anthropic') {
      res = await fetchImpl(`${url}/v1/messages`, {
        method: 'POST',
        headers: { 'content-type': 'application/json', 'x-api-key': settings.key,
                   'anthropic-version': '2023-06-01', 'anthropic-dangerous-direct-browser-access': 'true' },
        body: JSON.stringify({ model, max_tokens: 1024, system, messages: history }),
      });
      body = await res.json();
      if (!res.ok) throw new Error(body?.error?.message || `Claude answered ${res.status}.`);
      return (body.content || []).filter(c => c.type === 'text').map(c => c.text).join('');
    }
    if (settings.provider === 'openai') {
      res = await fetchImpl(`${url}/chat/completions`, {
        method: 'POST',
        headers: { 'content-type': 'application/json', authorization: `Bearer ${settings.key}` },
        body: JSON.stringify({ model, messages: [{ role: 'system', content: system }, ...history],
                               response_format: { type: 'json_object' } }),
      });
      body = await res.json();
      if (!res.ok) throw new Error(body?.error?.message || `The model answered ${res.status}.`);
      return body.choices?.[0]?.message?.content ?? '';
    }
    res = await fetchImpl(`${url}/api/chat`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ model, stream: false, format: 'json', think: false,
                             messages: [{ role: 'system', content: system }, ...history] }),
    });
    body = await res.json();
    if (!res.ok) throw new Error(body?.error || `Ollama answered ${res.status}.`);
    return body.message?.content ?? '';
  } catch (err) {
    if (err instanceof TypeError && settings.provider === 'ollama') {
      throw new Error(`Could not reach Ollama at ${url}. Start it with OLLAMA_ORIGINS=${globalThis.location?.origin || "*"} ollama serve, then try again.`);
    }
    if (err instanceof TypeError) throw new Error(`Could not reach ${url}. Check the address and your connection.`);
    throw err;
  }
}
