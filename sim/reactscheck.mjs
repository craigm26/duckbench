// The duck reacts to what is said, in node: site/reacts.mjs against the same
// sentences and rules as Duck Studio's DuckReactsTests.swift (duck-studio
// PR #101), so the Swift and the browser ports stay in step.
//
//   node sim/reactscheck.mjs
//
// Each block names the Swift test it mirrors. The gate, the real-duck moves
// and sounds, and the signed log have no browser counterpart and are not here.
// Exit 1 on any failure.
import * as R from '../site/reacts.mjs';
import fs from 'node:fs';

const fail = [];
const check = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) fail.push(what); };
const eq = (a, b) => JSON.stringify(a) === JSON.stringify(b);
const P = (reaction, sureness, cue, by) => ({ reaction, sureness, cue, by });

// testNeutralSentencesGetNoReaction
for (const said of ['', 'the table is brown', "it is three o'clock", 'my shoes are blue', 'walk to the door',
                    'I am not happy', "I don't love you", 'this is not cool']) {
  check(R.pick(said) === null, `neutral: "${said}" gets no reaction`);
}

// testClearFeelingsGetTheExpectedReactionAndAreSure
const expected = {
  'Hello duck!': 'hello', 'Good morning': 'hello', 'Bye bye': 'hello',
  'Good duck!': 'happy', 'I love you': 'happy', 'Thank you so much': 'happy', 'Yay': 'happy',
  'Wow!': 'excited', 'That was awesome': 'excited', "Let's go!": 'excited',
  'What is that?': 'curious', 'I wonder where the ball went': 'curious',
  "I'm sad": 'sad', 'I had a bad day': 'sad', 'It hurts': 'sad',
};
for (const [said, reaction] of Object.entries(expected)) {
  const p = R.pick(said);
  check(p && p.reaction === reaction && p.sureness === 'sure' && p.by === R.RULES_PROVIDER && p.cue,
        `"${said}" -> ${reaction}, sure (got ${p ? p.reaction + ', ' + p.sureness + ', cue "' + p.cue + '"' : 'nothing'})`);
}
// The browser's own sentence, from the task: the caption names the cue.
check(eq(R.pick('good duck'), P('happy', 'sure', 'good duck', R.RULES_PROVIDER)), '"good duck" -> happy, sure, cue "good duck"');

// testWeakCuesAreUnsureAndTwoClearFeelingsAreNotAGuess
check(eq(R.pick('that is nice'), P('happy', 'unsure', 'nice', R.RULES_PROVIDER)), '"that is nice" -> happy, unsure, cue "nice"');
check(R.pick('I am so tired')?.sureness === 'unsure', '"I am so tired" is unsure');
check(R.pick("hello, I'm sad") === null, 'two sure feelings at once is not a pick');
check(R.pick('nice but sorry') === null, 'two unsure feelings tie');
check(R.pick('good duck, that is nice')?.sureness === 'sure', 'a sure cue beats an unsure one for the same feeling');
check(R.pick('I never cry')?.reaction !== 'sad' && R.pick("don't cry") === null, 'never and don\'t cancel the cue after them');

// testLevelsFilterBySureness
const sure = P('happy', 'sure', 'yay', 'x'), unsure = P('happy', 'unsure', 'nice', 'x');
check(R.admits(sure, 'off') === null && R.admits(unsure, 'off') === null, 'Off: nothing');
check(eq(R.admits(sure, 'whenSure'), sure) && R.admits(unsure, 'whenSure') === null, 'Only when sure: sure only');
check(eq(R.admits(sure, 'whenUnsure'), sure) && eq(R.admits(unsure, 'whenUnsure'), unsure), 'Also when unsure: both');
check(R.LEVELS.every(l => R.admits(null, l) === null), 'neutral is never a reaction, at any level');
check(R.DEFAULT_LEVEL === 'whenSure', 'the default level is Only when sure');
check(eq(R.LEVELS.map(l => R.LEVEL_WORDS[l]), ['Off', 'Only when sure', 'Also when unsure']), 'level words match the app');

// testTheModelIsAskedOnlyWhenItCouldHelpAndCombinesWithoutGuessing
const sad = P('sad', 'sure', 'i m sad', 'rules'), weak = P('happy', 'unsure', 'nice', 'rules');
check(!R.shouldAskModel('off', null), 'never asks the model when reactions are off');
check(!R.shouldAskModel('whenSure', sad), 'never asks when the table is sure');
check(R.shouldAskModel('whenSure', weak) && R.shouldAskModel('whenUnsure', null), 'asks when the table is unsure or silent');
const mHappy = R.read('happy', 'sure', 'model'), mSad = R.read(' Sad ', 'unsure', 'model');
check(R.read('none', 'sure', 'model') === null && R.read('angry', 'sure', 'model') === null, 'none and off-the-list read as nothing');
check(eq(R.combine(sad, mHappy), sad), 'a sure table wins');
check(R.combine(weak, mHappy)?.sureness === 'sure', 'agreeing, the surer');
check(eq(R.combine(weak, mSad), P('sad', 'unsure', null, 'model')), 'disagreeing, the model\'s pick, unsure');
check(eq(R.combine(null, mHappy), mHappy) && eq(R.combine(weak, null), weak), 'one side alone stands');
check(eq(R.REACTION_WORDS, ['hello', 'happy', 'excited', 'curious', 'sad', 'none']), 'the closed list');

// testThePracticeDuckStrikesASavedPoseOrABuiltInOneInsideTheTravel
const C = JSON.parse(fs.readFileSync(new URL('../site/duckkit-constants.json', import.meta.url)));
for (const r of R.REACTIONS) {
  const q = R.builtInPose(r, C.jointNames, C.homePose);
  const inside = q.every((a, i) => a >= C.rangeLo[i] && a <= C.rangeHi[i]);
  check(q.length === 15 && !eq(q, C.homePose) && inside && eq(q, R.builtInPose(r, C.jointNames, C.homePose)),
        `built-in ${r} pose: 15 joints, not standing, inside the travel, stable`);
  const legs = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14];
  check(legs.every(i => q[i] === C.homePose[i]), `built-in ${r} pose moves only head, neck and beak`);
}
const mine = { name: 'Happy', angles: {} };
check(R.findPose('happy', [mine]) === mine && R.findPose('sad', [mine]) === null, 'a saved pose of the same name comes first; else the built-in');

// testEveryReactionHasOnePlainLineSayingWhatAndWhy
check(R.line(P('sad', 'unsure', null, 'm')) === 'Your duck looked sad on the screen, because the model on this phone read your words that way, though it was not sure.',
      'the Swift line for a practice pose, word for word');
check(R.caption(P('happy', 'sure', 'good duck', 'x')) === 'Your duck looked happy, because you said "good duck".', 'the browser caption: one line, what and why');
const lines = [R.HELD, R.CANCELLED, R.NEUTRAL, ...R.LEVELS.map(l => R.LEVEL_WORDS[l])];
for (const r of R.REACTIONS) {
  lines.push(R.caption(P(r, 'sure', 'x', 'x')), R.caption(P(r, 'unsure', null, 'x')), R.countdown(P(r, 'sure', 'x', 'x'), 3), R.line(P(r, 'sure', 'x', 'x')));
}
const jargon = ['gate', 'decision', 'skill', 'robot.', '—', '_', 'confidence'];
check(lines.every(l => jargon.every(j => !l.includes(j))), `no jargon or em-dashes in ${lines.length} lines`);
check(R.countdown(P('happy', 'sure', 'x', 'x'), 3) === 'Your duck will react in 3: it will look happy. Cancel to stop it.', 'countdown line');

// the table itself, so a change on either side shows up here
const swift = fs.existsSync(process.env.DUCKREACTS_SWIFT || '') ? fs.readFileSync(process.env.DUCKREACTS_SWIFT, 'utf8') : null;
if (swift) {
  const phrases = [...swift.matchAll(/c\(\.(\w+), \.(\w+), \[([^\]]*)\]\)/g)]
    .flatMap(m => [...m[3].matchAll(/"([^"]+)"/g)].map(p => `${m[1]}/${m[2]}/${p[1]}`));
  const mineT = R.CUES.map(c => `${c.reaction}/${c.sureness}/${c.phrase}`);
  check(eq(phrases, mineT), `phrase table matches DuckReacts.swift exactly (${mineT.length} cues)`);
} else {
  console.log('info set DUCKREACTS_SWIFT=path/to/DuckReacts.swift to also diff the phrase table');
}
console.log(`info ${R.CUES.length} cues, ${R.NEGATIONS.length} negations, ${R.RULES_VERSION}`);

console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
