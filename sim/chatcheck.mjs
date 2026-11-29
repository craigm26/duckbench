// The Studio chat, end to end in a real browser.
//
//   node sim/chatcheck.mjs [url]            canned Claude answers (no key, no network)
//   OLLAMA=1 node sim/chatcheck.mjs [url]   also one real sentence through local Ollama
//
// Unit rules first (chat.mjs in node), then the page: a canned motion that names a
// saved pose resolves, runs on the practice duck and keeps its keyframes; a canned
// pose is kept; a wrong joint word is refused with the nearest name. Exit 1 on failure.
import puppeteer from 'puppeteer-core';
import * as chat from '../site/chat.mjs';

const fail = [];
const check = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) fail.push(what); };
const sleep = ms => new Promise(r => setTimeout(r, ms));

// ── rules, no browser ───────────────────────────────────────────────────
const R = { names: ['left_hip_yaw','left_hip_roll','left_hip_pitch','left_knee','left_ankle','neck_pitch','head_pitch','head_yaw','head_roll','right_hip_yaw','right_hip_roll','right_hip_pitch','right_knee','right_ankle'],
            home: Array(14).fill(0), lo: Array(14).fill(-1), hi: Array(14).fill(1) };
check(JSON.stringify(chat.expand('knees', 20)) === JSON.stringify([['left_knee', 20], ['right_knee', -20]]), 'a pair word mirrors the right side');
check(chat.expand('Neck (-110° to 40°)', 5)[0][0] === 'neck_pitch', 'a trailing travel note is forgiven');
check(chat.closestJoint('left kne') === 'left knee', 'a near miss gets the nearest joint');
check(chat.jsonIn('Sure!\n```json\n{"a":1}\n```').a === 1, 'JSON inside a fence is found');
const m = chat.resolveMotion(chat.parse('{"name":"Nod","keys":[{"atSeconds":0.5,"moves":[{"joint":"neck","degrees":"200"}]}]}'), [], R, null);
check(m.frames[0].t === 0 && m.frames[1].pose[5] === 1 && m.frames.at(-1).pose.every(v => v === 0), 'starts standing, clamps 200 degrees to the travel, ends standing');
let threw = ''; try { chat.resolveMotion(chat.parse('{"name":"x","keys":[{"atSeconds":1,"pose":"Wave"}]}'), [{ name: 'Wing up' }], R, () => R.home); } catch (e) { threw = e.message; }
check(/no saved pose called "Wave"/.test(threw), 'an invented pose name is refused, not turned into standing');
const sys = chat.instructions(R, [{ name: 'Wing up', about: 'for greetings' }], () => 'neck +20°');
check(sys.includes('- Wing up (for greetings): neck +20°') && sys.includes('"pose":"Wing up"'), 'saved poses are offered by name in the instructions');

// ── the page ────────────────────────────────────────────────────────────
const URL_ = (process.argv[2] || 'http://127.0.0.1:8765/') + '?v=' + Date.now();
const browser = await puppeteer.launch({ executablePath: '/usr/bin/chromium', headless: 'new',
  args: ['--no-sandbox', '--disable-dev-shm-usage', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1400, height: 950 });
const errors = [];
page.on('pageerror', e => errors.push('pageerror: ' + e.message));
page.on('console', msg => { if (msg.type() === 'error' && !/Failed to load resource/.test(msg.text())) errors.push('console: ' + msg.text()); });

let next = '';
const seen = [];
await page.setRequestInterception(true);
page.on('request', r => {
  if (!r.url().startsWith('https://api.anthropic.com/')) return r.continue();
  if (r.method() === 'OPTIONS') return r.respond({ status: 204, headers: { 'access-control-allow-origin': '*', 'access-control-allow-headers': '*', 'access-control-allow-methods': 'POST' } });
  seen.push({ headers: r.headers(), body: JSON.parse(r.postData()) });
  r.respond({ status: 200, contentType: 'application/json', headers: { 'access-control-allow-origin': '*' },
              body: JSON.stringify({ content: [{ type: 'text', text: next }] }) });
});

await page.goto(URL_, { waitUntil: 'domcontentloaded', timeout: 120000 });
await page.waitForFunction(() => document.body.classList.contains('ready') && !document.getElementById('studioCard').hidden, { timeout: 240000 });
// one saved pose to refer to
await page.evaluate(() => {
  const s = window.__studio, angles = {};
  s.allNames().forEach((n, i) => { angles[n] = s.allHome()[i]; });
  angles.neck_pitch += 20 * Math.PI / 180;
  localStorage.setItem('studio.poses.v1', JSON.stringify([{ format: 'duck-pose/1', id: 'A', name: 'Wing up', about: 'for greetings', units: 'radians', angles, madeAt: 0, source: { kind: 'posed' } }]));
  localStorage.removeItem('studio.chat.v1');
});
await page.reload({ waitUntil: 'domcontentloaded' });
await page.waitForFunction(() => document.body.classList.contains('ready') && !document.getElementById('studioCard').hidden, { timeout: 240000 });
check(await page.$('#chatCard') !== null, 'the chat is in the Studio panel');

await page.evaluate(() => { document.querySelector('.chat-set').open = true; });
await page.select('#chatProvider', 'anthropic');
check(await page.$eval('#chatKeyRow', el => !el.hidden), 'choosing Claude asks for a key');
const ask = async text => {
  const before = await page.$$eval('#chatLog .chat-duck', l => l.length);
  await page.$eval('#chatInput', (el, t) => { el.value = t; }, text);
  await page.click('#chatSend');
  await page.waitForFunction(b => [...document.querySelectorAll('#chatLog .chat-duck')].filter(l => l.textContent !== 'Thinking…').length > b, { timeout: 180000 }, before);
  return page.$$eval('#chatLog .chat-duck', l => l.at(-1).textContent);
};
let said = await ask('wave hello');
check(/Paste your API key/.test(said), 'no key: the chat says so instead of calling out');
check(seen.length === 0, 'no request left the page without a key');
await page.type('#chatKey', 'sk-test');

next = '{"kind":"motion","name":"Greeting","keys":[{"atSeconds":0.8,"pose":"Wing up","moves":[{"joint":"head turn","degrees":15}]},{"atSeconds":1.6,"moves":[{"joint":"knees","degrees":10}]}]}';
said = await ask('greet me with my wing pose then dip');
check(/A motion, "Greeting": 4 keyframes/.test(said) && /Uses your poses: Wing up/.test(said), `a motion naming a saved pose resolves (${said.slice(0, 80)})`);
const req = seen.at(-1);
check(req && req.headers['x-api-key'] === 'sk-test' && req.headers['anthropic-dangerous-direct-browser-access'] === 'true', 'the key goes to Claude with the browser header');
check(req && req.body.system.includes('- Wing up (for greetings)'), 'the saved pose is in what Claude is told');
check(await page.evaluate(() => !JSON.parse(localStorage.getItem('studio.chat.v1')).key), 'the key is not stored unless "remember" is ticked');
await page.evaluate(() => [...document.querySelectorAll('#chatLog .chat-duck')].at(-1).querySelectorAll('button')[0].click());
await page.waitForFunction(() => window.__studio.isPlaying(), { timeout: 60000 }).catch(() => {});
check(await page.evaluate(() => window.__studio.isPlaying()), 'the drafted motion plays on the practice duck');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 60000 }).catch(() => {});
const h = +((await page.$eval('#hud', el => el.textContent)).match(/height ([\d.]+)/) || [])[1];
check(h > 0.08, `still standing after it (height ${h} m)`);
await page.evaluate(() => [...document.querySelectorAll('#chatLog .chat-duck')].at(-1).querySelectorAll('button')[2].click());
let kept = await page.evaluate(() => JSON.parse(localStorage.getItem('studio.poses.v1')));
check(kept.some(p => p.name === 'Greeting 1') && kept.some(p => p.name === 'Greeting 2'), 'its two moving keyframes are kept as poses');

next = 'Here you go: {"kind":"pose","name":"Shy","about":"looking away","from":"Wing up","moves":[{"joint":"head turn","degrees":-30},{"joint":"beak","degrees":10}]}';
said = await ask('save a shy pose from my wing pose');
check(/A pose, "Shy"/.test(said) && /Starts from "Wing up"/.test(said) && /no beak motor/.test(said), 'a pose reply is read, from a saved pose, beak noted');
await page.evaluate(() => [...document.querySelectorAll('#chatLog .chat-duck')].at(-1).querySelector('button').click());
kept = await page.evaluate(() => JSON.parse(localStorage.getItem('studio.poses.v1')));
const shy = kept.find(p => p.name === 'Shy');
check(shy && Math.abs((shy.angles.head_yaw) - (-30 * Math.PI / 180)) < 0.02 && shy.angles.neck_pitch > 0.6, 'the chat pose is kept with the wing pose under it');
check(req && seen.at(-1).body.messages.length === 3, 'the conversation carries the earlier turns');

next = '{"kind":"motion","name":"Flap","keys":[{"atSeconds":0.5,"moves":[{"joint":"left wing","degrees":30}]}]}';
said = await ask('flap your wings');
check(/"left wing" is not a joint this robot has/.test(said), 'a joint the duck lacks is refused in words');

if (process.env.OLLAMA) {
  await page.select('#chatProvider', 'ollama');
  await page.$eval('#chatModel', el => { el.value = ''; });
  const t0 = Date.now();
  said = await ask('nod twice slowly');
  check(/^A (motion|pose)/.test(said), `real Ollama answer resolves in ${((Date.now() - t0) / 1000).toFixed(0)} s: ${said.slice(0, 100)}`);
}
check(errors.length === 0, 'no page errors' + (errors.length ? ': ' + errors.join(' | ') : ''));
await browser.close();
console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
