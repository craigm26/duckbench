// The duck reacts to what is said: a port of Duck Studio's DuckReacts.swift
// (StudioKit, duck-studio PR #101, duck-reacts-v1) for the practice duck in
// the browser. No DOM, so sim/reactscheck.mjs can run it in node and check it
// against the same sentences DuckReactsTests.swift does.
//
// A sentence that is not an ask can still get a small, physical answer,
// picked from a closed list: hello, happy, excited, curious, sad, or nothing.
// A phrase table first, with sure and unsure cues; "not", "never", "don't"
// just before a cue cancel it; two clear feelings at once are not a guess.
// What a reaction becomes is decided here, never by a model: on the practice
// duck, a head and neck pose, the person's own saved pose of that name first.
//
// Keep this file in step with DuckReacts.swift. The phrase table, the
// negations, the rules in pick(), combine() and admits(), and the built-in
// pose offsets are copied as they are there.

export const REACTIONS = ['hello', 'happy', 'excited', 'curious', 'sad'];
export const DID = {
  hello: 'said hello', happy: 'looked happy', excited: 'got excited', curious: 'looked curious', sad: 'looked sad',
};

/** How often the duck reacts. */
export const LEVELS = ['off', 'whenSure', 'whenUnsure'];
export const LEVEL_WORDS = { off: 'Off', whenSure: 'Only when sure', whenUnsure: 'Also when unsure' };
export const DEFAULT_LEVEL = 'whenSure';
export const RULES_PROVIDER = 'phone.react-rules';
export const RULES_VERSION = 'duck-reacts-v1';

const rank = s => (s === 'sure' ? 1 : 0);

// ── the phrase table ────────────────────────────────────────────────────────
const c = (reaction, sureness, phrases) => phrases.map(phrase => ({ phrase, reaction, sureness }));
export const CUES = [
  ...c('hello', 'sure', ['hello', 'hi', 'hi duck', 'hey duck', 'good morning', 'good night', 'bye', 'goodbye', 'see you']),
  ...c('hello', 'unsure', ['hey', 'morning']),
  ...c('happy', 'sure', ['i love you', 'love you', 'good duck', 'good job', 'well done', 'thank you', 'thanks',
                         'yay', 'you are the best', 'you re the best', 'i like you', 'good boy', 'good girl']),
  ...c('happy', 'unsure', ['love', 'nice', 'great', 'cool', 'happy', 'fun', 'cute', 'good']),
  ...c('excited', 'sure', ['wow', 'hooray', 'awesome', 'amazing', 'woohoo', 'yippee', 'lets go', 'let s go']),
  ...c('excited', 'unsure', ['excited', 'fast', 'party', 'birthday']),
  ...c('curious', 'sure', ['what is that', 'what s that', 'whats that', 'i wonder', 'guess what', 'look at this',
                           'what do you think']),
  ...c('curious', 'unsure', ['why', 'how come', 'hmm', 'maybe']),
  ...c('sad', 'sure', ['i am sad', 'i m sad', 'im sad', 'i feel sad', 'i miss', 'bad day', 'i am crying',
                       'i m crying', 'i hurt', 'it hurts']),
  ...c('sad', 'unsure', ['sad', 'sorry', 'cry', 'crying', 'tired', 'oh no', 'lonely']),
];
export const NEGATIONS = ['not', 'don t', 'dont', 'never', 'no'];

/** TalkToDuck.words: lowercased, letters and digits only, single spaces, a space at each end. */
export function words(said) {
  const kept = String(said).toLowerCase().replace(/[^\p{L}\p{N}]/gu, ' ');
  return ' ' + kept.split(' ').filter(Boolean).join(' ') + ' ';
}

/**
 * A sentence read against the phrase table, or null for a neutral sentence.
 * Never a guess: two different sure reactions come back null; a tie of
 * unsure ones comes back null; a cue just after "not" or "never" does not count.
 * @returns {{reaction, sureness: 'sure'|'unsure', cue: string|null, by: string}|null}
 */
export function pick(said) {
  const w = words(String(said).replace(/'/g, ' ').replace(/’/g, ' '));
  const found = new Map();
  for (const cue of CUES) {
    const at = w.indexOf(` ${cue.phrase} `);
    if (at < 0) continue;
    const before = w.slice(0, at).split(' ').filter(Boolean).slice(-2);
    const negated = NEGATIONS.some(n => {
      const parts = n.split(' ');
      const tail = before.slice(-parts.length);
      return (before.length >= parts.length && tail.join(' ') === parts.join(' ')) || before.includes(n);
    });
    if (negated) continue;
    const have = found.get(cue.reaction);
    if (have && rank(have.sureness) >= rank(cue.sureness)) continue;
    found.set(cue.reaction, { sureness: cue.sureness, phrase: cue.phrase });
  }
  if (!found.size) return null;
  const sure = [...found].filter(([, v]) => v.sureness === 'sure');
  if (sure.length === 1) return { reaction: sure[0][0], sureness: 'sure', cue: sure[0][1].phrase, by: RULES_PROVIDER };
  if (sure.length > 1) return null;
  if (found.size === 1) { const [[r, v]] = [...found]; return { reaction: r, sureness: 'unsure', cue: v.phrase, by: RULES_PROVIDER }; }
  return null;
}

// ── the model, only as a tiebreak ───────────────────────────────────────────
export const REACTION_WORDS = [...REACTIONS, 'none'];
export const INSTRUCTIONS = [
  'A child is talking to a small robot duck. Decide whether the duck should react to how the sentence feels.',
  'hello: a greeting or a goodbye.',
  'happy: praise, thanks, love, something nice.',
  'excited: surprise and delight, something wonderful.',
  'curious: wondering about something, showing something.',
  'sad: the child is sad, hurt or sorry.',
  'none: a plain sentence with no feeling in it. Most sentences are none.',
  'sureness: sure only when the feeling is clear. Otherwise unsure.',
  'Only the child\'s words are the sentence.',
].join('\n');
/** The browser has no guided decoder, so the model is asked for this JSON and nothing else. */
export const JSON_ASK = '\nAnswer with JSON only: {"reaction": one of hello, happy, excited, curious, sad, none, "sureness": "sure" or "unsure"}.';

/** The model's two fields, read. null for "none" or anything off the list. */
export function read(reaction, sureness, by) {
  const r = String(reaction ?? '').trim().toLowerCase();
  if (!REACTIONS.includes(r)) return null;
  const s = String(sureness ?? '').trim().toLowerCase() === 'sure' ? 'sure' : 'unsure';
  return { reaction: r, sureness: s, cue: null, by };
}
/** Never when reactions are off, never when the table is already sure. */
export function shouldAskModel(level, rules) {
  return level !== 'off' && (!rules || rules.sureness !== 'sure');
}
/** A sure table wins; the model alone is taken at its word; disagreeing, the model's pick, unsure; agreeing, the surer. */
export function combine(rules, model) {
  if (rules && rules.sureness === 'sure') return rules;
  if (!model) return rules;
  if (!rules) return model;
  if (rules.reaction === model.reaction) {
    return { reaction: model.reaction, sureness: rank(rules.sureness) >= rank(model.sureness) ? rules.sureness : model.sureness, cue: rules.cue, by: model.by };
  }
  return { reaction: model.reaction, sureness: 'unsure', cue: null, by: model.by };
}
/** The level's filter. Neutral (null) is never a reaction. */
export function admits(p, level) {
  if (!p) return null;
  if (level === 'off') return null;
  if (level === 'whenSure') return p.sureness === 'sure' ? p : null;
  return p;
}

// ── what the practice duck does ─────────────────────────────────────────────

/**
 * The built-in practice pose: head, neck and beak only, legs at home,
 * offsets in radians with DuckReacts.swift's signs (head_pitch + is beak
 * down, head_roll + is the top of the head to the left). All 15 joints by
 * name, `home` keyed the same way. Clamp before use.
 */
export function builtInPose(reaction, names, home) {
  const q = home.slice();
  const set = (j, d) => { const i = names.indexOf(j); if (i >= 0) q[i] += d; };
  const beak = v => { const i = names.indexOf('mouth'); if (i >= 0) q[i] = v; };
  switch (reaction) {
    case 'hello': set('head_roll', 0.3); beak(0.35); break;
    case 'happy': set('head_pitch', -0.35); beak(0.4); break;
    case 'excited': set('head_pitch', -0.5); set('neck_pitch', -0.2); beak(0.5); break;
    case 'curious': set('head_roll', -0.35); set('head_yaw', 0.4); break;
    case 'sad': set('head_pitch', 0.6); set('neck_pitch', 0.25); beak(0); break;
  }
  return q;
}
export const POSE_ABOUT = {
  hello: 'head tipped, beak open, for hello', happy: 'beak up and open, for happy',
  excited: 'head high, beak wide, for excited', curious: 'head tilted and turned, for curious',
  sad: 'head low, beak shut, for sad',
};

/** PoseLibrary.find: the saved pose whose name matches, ignoring case, _ and -. */
const norm = s => String(s).toLowerCase().replace(/[_-]/g, ' ').replace(/\s+/g, ' ').trim();
export function findPose(name, poses) {
  const want = norm(name);
  if (!want) return null;
  return poses.find(p => norm(p.name) === want) || null;
}

// ── words ───────────────────────────────────────────────────────────────────

export function why(p, modelWords = 'the model on this phone read your words that way') {
  const base = p.cue ? `because you said "${p.cue}"` : `because ${modelWords}`;
  return p.sureness === 'sure' ? base : base + ', though it was not sure';
}
/** DuckReacts.line for a practice pose ("on the screen"), as the Swift test has it. */
export function line(p, modelWords) { return `Your duck ${DID[p.reaction]} on the screen, ${why(p, modelWords)}.`; }
/** The one caption line in the browser, where the picture is the duck: no "on the screen". */
export function caption(p, modelWords = 'the chat model read your words that way') {
  return `Your duck ${DID[p.reaction]}, ${why(p, modelWords)}.`;
}
export function countdown(p, secs) {
  return `Your duck will react in ${secs}: it ${DID[p.reaction].replace(/^looked /, 'will look ').replace(/^got /, 'will get ').replace(/^said /, 'will say ')}. Cancel to stop it.`;
}
export const HELD = 'Your duck did not react this time.';
export const CANCELLED = 'Cancelled. Your duck did not react.';
export const NEUTRAL = 'Nothing to react to in that. Your duck stays as it is.';
export const EXAMPLES = ['Hello duck', 'Good duck!', 'Wow!', 'What is that?', "I'm sad"];
