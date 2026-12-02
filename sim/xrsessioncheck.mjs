// The play modes and the in-headset wiring, in a real browser with a pretend headset.
//
//   node sim/xrsessioncheck.mjs [url]
//
// Part one drives the play modes on the flat page (the Play and XR card and
// clicks on the picture): captions, send to a spot, plan then Go (a walk and
// a Studio motion), pose by dragging, the safe area, the laser pointer, the
// ball and the race track.
//
// Part two stands in a small fake WebXR (navigator.xr, a session, an
// XRWebGLLayer, a right and a left controller with rays) and drives the same
// modes through it, reading back the caption text painted for the headset.
// It checks the wiring only. Whether a real headset fires the same events,
// and whether the caption is readable in one, is not something this can tell.
// Exit 1 on any failure.
import puppeteer from 'puppeteer-core';

const URL_ = (process.argv[2] || 'http://127.0.0.1:8765/') + '?demo=1&v=' + Date.now();
const browser = await puppeteer.launch({
  executablePath: '/usr/bin/chromium', headless: 'new', protocolTimeout: 300000,
  args: ['--no-sandbox', '--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
});
const page = await browser.newPage();
await page.setViewport({ width: 1400, height: 950 });
const errors = [];
page.on('pageerror', e => errors.push('pageerror: ' + e.message));
page.on('console', m => { if (m.type() === 'error' && !/Failed to load resource/.test(m.text())) errors.push('console: ' + m.text()); });
const fail = [];
const check = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) fail.push(what); };
const sleep = ms => new Promise(r => setTimeout(r, ms));

await page.evaluateOnNewDocument(() => {
  // Every string painted on any 2D canvas, so the caption can be read back.
  window.__painted = [];
  const ft = CanvasRenderingContext2D.prototype.fillText;
  CanvasRenderingContext2D.prototype.fillText = function (t, ...rest) {
    window.__painted.push(String(t)); if (window.__painted.length > 400) window.__painted.splice(0, 200);
    return ft.call(this, t, ...rest);
  };

  // Right controller ray: from (0.2, 1.2, -0.3), facing -z, pitched 60 degrees
  // down, so it meets the floor about 70 cm ahead.
  const pitch = q => ({ x: Math.sin(q / 2), y: 0, z: 0, w: Math.cos(q / 2) });
  const ctrl = { handedness: 'right', targetRayMode: 'tracked-pointer', gripSpace: { g: 'right' }, targetRaySpace: { r: 'right' },
                 gamepad: { axes: [0, 0, 0, 0], buttons: [] }, hand: null };
  const left = { handedness: 'left', targetRayMode: 'tracked-pointer', gripSpace: { g: 'left' }, targetRaySpace: { r: 'left' },
                 gamepad: { axes: [0, 0, 0, 0], buttons: [] }, hand: null };
  let session = null, headYaw = 0;
  const persp = (f, a, n, fa) => { const t = 1 / Math.tan(f / 2);
    return new Float32Array([t / a, 0, 0, 0, 0, t, 0, 0, 0, 0, (fa + n) / (n - fa), -1, 0, 0, 2 * fa * n / (n - fa), 0]); };
  class FakeSession extends EventTarget {
    constructor() { super(); this.inputSources = [ctrl, left]; this.renderState = {}; this.ended = false; }
    updateRenderState(s) { Object.assign(this.renderState, s); }
    async requestReferenceSpace() { return {}; }
    requestAnimationFrame(cb) {
      setTimeout(() => {
        if (this.ended) return;
        const frame = {
          getViewerPose: () => ({
            transform: { position: { x: 0, y: 1.6, z: 0 }, orientation: { x: 0, y: Math.sin(headYaw / 2), z: 0, w: Math.cos(headYaw / 2) } },
            views: [{ transform: { inverse: { matrix: new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,-1.6,0,1]) } },
                      projectionMatrix: persp(1.2, 1, 0.05, 20) }],
          }),
          getPose: s => {
            const side = s.g || s.r;
            const position = side === 'left' ? { x: -0.2, y: 1.2, z: -0.3 } : { x: 0.2, y: 1.2, z: -0.3 };
            return { transform: { position, orientation: s.r ? pitch(-Math.PI / 3) : { x: 0, y: 0, z: 0, w: 1 } } };
          },
        };
        cb(performance.now(), frame);
      }, 16);
      return 1;
    }
    async end() { this.ended = true; this.dispatchEvent(new Event('end')); }
  }
  const fire = (type, src) => { const e = new Event(type); e.inputSource = src; session.dispatchEvent(e); };
  window.XRWebGLLayer = class { constructor(s, gl) { this.framebuffer = null; this.gl = gl; }
    getViewport() { return { x: 0, y: 0, width: this.gl.drawingBufferWidth, height: this.gl.drawingBufferHeight }; } };
  WebGLRenderingContext.prototype.makeXRCompatible = async function () {};
  Object.defineProperty(navigator, 'xr', { configurable: true, value: {
    isSessionSupported: async mode => mode === 'immersive-vr',
    requestSession: async () => (session = new FakeSession()),
  } });
  // A pretend speech recogniser: hears window.__speech, word by word.
  window.__speech = 'wow';
  window.SpeechRecognition = window.webkitSpeechRecognition = class {
    start() {
      const words = String(window.__speech).split(' ');
      const res = (t, fin) => { const r = [{ transcript: t }]; r.isFinal = fin; return r; };
      setTimeout(() => this.onresult?.({ resultIndex: 0, results: [res(words[0], false)] }), 100);
      setTimeout(() => this.onresult?.({ resultIndex: 0, results: [res(words.join(' '), true)] }), 300);
      setTimeout(() => this.onend?.(), 400);
    }
    stop() {}
  };
  window.__xrMock = {
    stick(x, y) { ctrl.gamepad.axes = [0, 0, x, y]; },
    tap(which = 'right') { const s = which === 'left' ? left : ctrl; fire('selectstart', s); setTimeout(() => fire('selectend', s), 80); },
    press(which = 'right') { fire('selectstart', which === 'left' ? left : ctrl); },
    release(which = 'right') { fire('selectend', which === 'left' ? left : ctrl); },
    squeeze() { fire('squeezestart', ctrl); setTimeout(() => fire('squeezeend', ctrl), 80); },
    headYaw(a) { headYaw = a; },
    active: () => !!session && !session.ended,
  };
});

await page.goto(URL_, { waitUntil: 'domcontentloaded', timeout: 120000 });
await page.waitForFunction(() => document.body.classList.contains('ready') && window.__play, { timeout: 240000 });
await page.evaluate(() => {
  const s = window.__studio, angles = {};
  s.allNames().forEach((n, i) => { angles[n] = s.allHome()[i]; });
  angles.neck_pitch += 20 * Math.PI / 180;
  localStorage.setItem('studio.poses.v1', JSON.stringify([{ format: 'duck-pose/1', id: 'A', name: 'Wing up', about: '', units: 'radians', angles, madeAt: 0, source: { kind: 'posed' } }]));
});

const P = (fn, ...a) => page.evaluate(fn, ...a);
const caps = () => P(() => window.__play.captions.join(' | '));
const says = () => P(() => document.getElementById('duckSays').textContent);
const place = (x, y = 0) => P((x, y) => window.__demo.place(x, y), x, y);
const mode = id => page.select('#playMode', id);
const poseNow = () => P(() => window.__play.snapshot());

// ══ part one: the flat page ══════════════════════════════════════════════════
console.log('-- flat page');
check(await P(() => !!document.getElementById('playCard') && document.querySelectorAll('#playMode option').length === 10),
  'the Play and XR card is on the page with Off and nine modes');
check(await P(() => !!document.getElementById('xrhelp') && document.querySelectorAll('#xrhelp details').length === 7),
  'the "Use it in XR" section has seven device guides');
check(await P(() => document.querySelectorAll('#wild li').length >= 15 && document.querySelectorAll('#wild li b.built').length >= 6),
  'the wild ideas list is on the page, built ones marked');

// captions for state changes: sit, stand
await page.keyboard.press('c');
await page.waitForFunction(() => window.__play.captions.some(c => /sat down|doing: Sit/.test(c)), { timeout: 30000 }).catch(() => {});
let c = await caps();
check(/sat down|doing: Sit/.test(c), 'caption when the duck sits');
await sleep(2500);
await page.keyboard.press('v');
await page.waitForFunction(() => window.__play.captions.some(c => /stood up|Done\. The duck is standing|doing: Stand up/.test(c)), { timeout: 30000 }).catch(() => {});
c = await caps();
check(/stood up|Done\. The duck is standing|doing: Stand up/.test(c), 'caption when the duck stands up');
check((await says()).length > 5, `the big caption line on the page shows it ("${await says()}")`);
await page.keyboard.press('r');
await sleep(500);

// send to a spot, by clicking the picture
await place(0, 0);
await mode('spot');
const box = await (await page.$('#view')).boundingBox();
await page.mouse.click(box.x + box.width * 0.42, box.y + box.height * 0.62);
await sleep(300);
let s = await poseNow();
check(Array.isArray(s.spot), `a click on the picture picks a floor spot (${s.spot && s.spot.map(v => v.toFixed(2))})`);
check(await P(() => window.__play.gotoState().state === 'running'), 'the approach controller is walking the duck there');
check(/Walking to the spot/.test(await caps()), 'caption: walking to the spot');
await sleep(400);
await page.waitForFunction(() => window.__play.gotoState().state !== 'running', { timeout: 90000 }).catch(() => {});
c = await caps();
check(/Reached the spot/.test(c), 'the duck reaches the clicked spot and the caption says so' + (/Could not/.test(c) ? ': ' + c.match(/Could not get there[^|]*/)[0] : ''));

// plan, then Go: a walk
await place(0, 0);
await mode('plan');
await P(() => window.__play.doAt([0.35, 0]));
await sleep(300);
check(await P(() => window.__play.hasGhost()), 'plan: a see-through ghost duck shows the planned walk');
check(await P(() => document.getElementById('playConfirm').textContent === 'Go' && !document.getElementById('playConfirm').hidden), 'plan: the Go button appears');
check(await P(() => !document.getElementById('realDuck').hidden && document.querySelector('#realDuck button').disabled
  && /official Microduck app/.test(document.getElementById('realDuckWhy').textContent)), 'plan: "send to a real duck" is shown disabled, with the reason');
const x0 = await P(() => window.__demo.x());
await page.click('#playConfirm');
await sleep(300);
check(await P(() => window.__play.gotoState().state === 'running') && !(await P(() => window.__play.hasGhost())), 'Go runs the plan on the practice duck and the ghost goes');
await sleep(5000);
const x1 = await P(() => window.__demo.x());
check(x1 - x0 > 0.08, `the duck walks the plan (${(x1 - x0).toFixed(3)} m along x)`);
await P(() => window.__play.clear());

// plan, then Go: a Studio motion
await P(() => { window.__demo.place(0, 0); });
await P(() => {
  const h = window.__studio.home(); const n = h.slice(); n[5] += 0.4;
  window.__play.planMotion([{ t: 0.8, pose: n }, { t: 1.6, pose: h }], 'a nod');
});
check(await P(() => window.__play.hasGhost()), 'plan: the Studio motion plays as a ghost');
await page.click('#playConfirm');
await page.waitForFunction(() => window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
check(await P(() => window.__studio.isPlaying()), 'Go plays the motion on the practice duck');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});

// pose with your hands: drag on the picture, keep
await mode('posehand');
await page.mouse.move(box.x + box.width * 0.4, box.y + box.height * 0.5);
await page.mouse.down();
await page.mouse.move(box.x + box.width * 0.4 - 60, box.y + box.height * 0.5 - 30, { steps: 6 });
await page.mouse.up();
await sleep(300);
s = await poseNow();
const home = await P(() => window.__studio.home());
check(s.hand && Math.abs(s.hand[7] - home[7]) > 0.2 && Math.abs(s.hand[6] - home[6]) > 0.1, `dragging turns and nods the ghost head (turn ${(s.hand[7] - home[7]).toFixed(2)}, nod ${(s.hand[6] - home[6]).toFixed(2)} rad)`);
check(await P(() => window.__play.hasGhost()), 'the hand pose shows as a ghost first');
await page.click('#playConfirm');
await sleep(400);
const kept = await P(() => JSON.parse(localStorage.getItem('studio.poses.v1') || '[]'));
const hk = kept.find(p => /^Hand pose/.test(p.name));
check(hk && hk.format === 'duck-pose/1' && Object.keys(hk.angles).length === 15, 'Keep saves it to the Studio pose library as duck-pose/1');
check(await P(() => [...document.querySelectorAll('.studio-pose')].some(el => /Hand pose/.test(el.textContent))), 'the Poses panel lists it straight away');

// safe area: a 60 cm square, then drive at the edge
await place(0, 0);
await mode('safe');
for (const pt of [[-0.3, -0.3], [0.3, -0.3], [0.3, 0.3], [-0.3, 0.3]]) await P(pt => window.__play.doAt(pt), pt);
await page.waitForFunction(() => document.getElementById('playConfirm').textContent === 'Close', { timeout: 5000 }).catch(() => {});
check(await P(() => document.getElementById('playConfirm').textContent === 'Close'), 'safe area: the Close button appears');
await page.click('#playConfirm');
await sleep(200);
check((await poseNow()).safe.closed, 'safe area: closed with four corners');
await page.keyboard.down('ArrowUp'); await sleep(7000); await page.keyboard.up('ArrowUp');
const xs = await P(() => window.__demo.x());
c = await caps();
check(xs < 0.36, `safe area: held forward for 7 s, the duck stays inside (x ${xs.toFixed(3)} m, edge at 0.30)`);
check(/Stopped at the edge of the safe area/.test(c), 'safe area: caption says it stopped at the edge');
await P(() => window.__play.clear());

// laser pointer
await place(0, 0);
await mode('laser');
await P(() => window.__play.doAt([0.6, 0]));
const lx0 = await P(() => window.__demo.x());
await sleep(5000);
const lx1 = await P(() => window.__demo.x());
check(lx1 - lx0 > 0.1, `laser: the duck chases the dot (${(lx1 - lx0).toFixed(3)} m toward it)`);
await mode('drive');

// ball
await place(0, 0);
await mode('ball');
await page.click('#playDrop');
await sleep(300);
const b0 = await P(() => window.__play.ballPos());
const bx0 = await P(() => window.__demo.x());
check(b0 && Math.abs(b0[0] - bx0 - 0.11) < 0.03 && Math.abs(b0[1] - 0.045) < 0.03, `ball: Drop puts it in front of the left foot (${b0 && b0.map(v => v.toFixed(2))})`);
await page.click('#playConfirm');
await sleep(400);
c = await caps();
check(/Kicking with the left foot/.test(c), 'ball: Kick picks the left foot and kicks');
await sleep(4500);
const b1 = await P(() => window.__play.ballPos());
const moved = Math.hypot(b1[0] - b0[0], b1[1] - b0[1]);
check(moved > 0.1, `ball: the kick sends it ${(moved * 100).toFixed(0)} cm`);

// talk to the duck: the reactions, typed
const chatCalls = [];
await page.setRequestInterception(true);
page.on('request', r => {
  if (!r.url().startsWith('https://api.anthropic.com/')) return r.continue();
  if (r.method() === 'OPTIONS') return r.respond({ status: 204, headers: { 'access-control-allow-origin': '*', 'access-control-allow-headers': '*', 'access-control-allow-methods': 'POST' } });
  chatCalls.push(JSON.parse(r.postData()));
  r.respond({ status: 200, contentType: 'application/json', headers: { 'access-control-allow-origin': '*' },
              body: JSON.stringify({ content: [{ type: 'text', text: '{"reaction":"happy","sureness":"sure"}' }] }) });
});
await page.keyboard.press('r');
await sleep(500);
await mode('talk');
await page.waitForFunction(() => !document.getElementById('talkBox').hidden, { timeout: 5000 }).catch(() => {});
check(await P(() => !document.getElementById('talkBox').hidden && document.querySelectorAll('#talkExamples button').length === 5
  && document.getElementById('talkLevel').value === 'whenSure'), 'talk: text box, five example sentences, level Only when sure by default');
await P(() => { const s = window.__studio; window.__played = []; const orig = s.play.bind(s); s.play = (t, b) => { window.__played.push(t); return orig(t, b); }; });
const sayText = async t => { await page.click('#talkText'); await page.keyboard.type(t); await page.keyboard.press('Enter'); };
await sayText('good duck');
await sleep(300);
check(/will react in 3: it will look happy/.test(await says()), `talk: "good duck" starts a visible countdown ("${await says()}")`);
check(await P(() => document.getElementById('playConfirm').textContent === 'Cancel' && !document.getElementById('playConfirm').hidden), 'talk: a Cancel button shows during the countdown');
await page.waitForFunction(() => window.__played.length === 1, { timeout: 15000 }).catch(() => {});
await sleep(300);
check(await P(() => window.__played.length === 1), 'talk: after 3 seconds the practice duck strikes the happy pose');
check((await caps()).includes('Your duck looked happy, because you said "good duck".'), 'talk: one caption line says what and why');
const happyTrack = await P(() => window.__played[0]);
const h0 = await P(() => window.__studio.home());
check(happyTrack && happyTrack[0].pose[6] < h0[6] - 0.3 && happyTrack[0].pose[0] === h0[0], 'talk: the built-in happy pose lifts the head (beak up), legs at home');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
await sayText('the table is brown');
await sleep(300);
check(/Nothing to react to/.test(await says()) && (await P(() => window.__played.length)) === 1, 'talk: a plain sentence gets no reaction');
await sayText('Wow!');
await sleep(800);
await page.click('#playConfirm');
await sleep(3500);
check(/Cancelled/.test(await caps()) && (await P(() => window.__played.length)) === 1, 'talk: Cancel stops the reaction before it happens');
await sayText('that is nice');
await sleep(400);
check(/did not react this time/.test(await says()), 'talk: an unsure cue is held at Only when sure');
check(chatCalls.length === 0, 'talk: with the tiebreak box unticked, no request leaves the page');
await page.select('#talkLevel', 'whenUnsure');
await sayText('that is nice');
await page.waitForFunction(() => window.__played.length === 2, { timeout: 15000 }).catch(() => {});
await sleep(300);
check((await caps()).includes('because you said "nice", though it was not sure.'), 'talk: Also when unsure reacts, and says it was not sure');
check(await P(() => localStorage.getItem('talk.reactLevel') === 'whenUnsure'), 'talk: the level is kept under the same key as the iPhone app');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
await page.select('#talkLevel', 'off');
await sayText('good duck');
await sleep(300);
check(/Reactions are off/.test(await says()), 'talk: Off means no reaction, and the caption says so');
await page.select('#talkLevel', 'whenSure');
// a saved pose called "happy" comes first
await P(() => {
  const s = window.__studio, angles = {};
  s.allNames().forEach((n, i) => { angles[n] = s.allHome()[i]; });
  angles.head_yaw = 0.7;
  const list = JSON.parse(localStorage.getItem('studio.poses.v1'));
  list.push({ format: 'duck-pose/1', id: 'H', name: 'Happy', about: '', units: 'radians', angles, madeAt: 0, source: { kind: 'posed' } });
  localStorage.setItem('studio.poses.v1', JSON.stringify(list));
});
await page.click('#talkExamples button:nth-child(2)');
await page.waitForFunction(() => window.__played.length === 3, { timeout: 15000 }).catch(() => {});
check(await P(() => window.__played[2] && Math.abs(window.__played[2][0].pose[7] - 0.7) < 1e-6), 'talk: your own saved pose named Happy is used before the built-in one (example button "Good duck!")');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
// the chat model as a tiebreak, only when ticked and set up
await page.click('#talkModel');
await sayText('that is nice');
await sleep(500);
check(chatCalls.length === 0 && /did not react/.test(await says()), 'talk: ticked but no chat provider set up: still no request');
await P(() => localStorage.setItem('studio.chat.v1', JSON.stringify({ provider: 'anthropic', key: 'test-key', model: '', url: '' })));
await sayText('that is nice');
await page.waitForFunction(() => window.__played.length === 4, { timeout: 20000 }).catch(() => {});
check(chatCalls.length === 1 && /happy/.test(chatCalls[0].system) && chatCalls[0].messages[0].content === 'that is nice', 'talk: ticked and set up, an unsure sentence asks the chat model once');
check((await caps()).includes('Your duck looked happy, because you said "nice".'), 'talk: the model agreeing makes it sure; the caption still names the words');
await sayText('good duck');
await sleep(400);
check(chatCalls.length === 1, 'talk: a sure sentence never asks the model');
await P(() => window.__play.cancelReaction());
await page.click('#talkModel');
await P(() => localStorage.removeItem('studio.chat.v1'));
await page.setRequestInterception(false);
// the microphone (a pretend recogniser), and the fallback without one
await P(() => { window.__speech = 'hello duck'; });
await page.click('#talkListen');
await sleep(800);
c = await caps();
check(/Hearing: "hello"/.test(c) && /Heard: "hello duck"/.test(c) && /will react in 3: it will say hello/.test(c), 'talk: listen shows the words as they are heard, then counts down');
await P(() => window.__play.cancelReaction());
await P(() => { window.__savedSR = window.webkitSpeechRecognition; delete window.webkitSpeechRecognition; delete window.SpeechRecognition; });
await P(() => window.__play.listenOnce());
await sleep(400);
c = await caps();
check(/no speech recognition/.test(c) && /You said: "Hello duck"/.test(c), 'talk: with no speech recognition, the caption says so and uses an example sentence');
await P(() => window.__play.cancelReaction());
await P(() => { window.SpeechRecognition = window.webkitSpeechRecognition = window.__savedSR; });
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});

// race track: three gates, then pass through them by placing the duck
await page.keyboard.press('r');
await sleep(300);
await mode('race');
for (const pt of [[0, 0], [0.5, 0], [0.5, 0.5]]) await P(pt => window.__play.doAt(pt), pt);
await page.click('#playConfirm');
for (const [x, y] of [[1, 1], [0, 0], [0.5, 0], [0.5, 0.5], [0, 0]]) { await place(x, y); await sleep(400); }
s = await poseNow();
c = await caps();
check(/clock is running/.test(c) && /Lap 1: [\d.]+ s/.test(c) && s.race.lap === 1, 'race: start at gate 1, gates in order, a lap time: ' + (c.match(/Lap 1: [\d.]+ s/) || [''])[0]);
await mode('drive');
await page.keyboard.press('r');

// ══ part two: in a pretend headset ═══════════════════════════════════════════
console.log('-- pretend headset');
const btn = await page.$eval('#xr', b => ({ hidden: b.hidden, text: b.textContent }));
check(!btn.hidden && btn.text === 'VR', `the VR button shows when only immersive-vr is offered (${btn.text})`);
await page.click('#xr');
await page.waitForFunction(() => document.getElementById('xr').textContent === 'exit', { timeout: 20000 }).catch(() => {});
check(await P(() => window.__xrMock.active()), 'a session starts and the button says exit');
await sleep(800);
const painted = () => P(() => window.__painted.slice(-60).join(' | '));
const paintedText = () => P(() => window.__painted.slice(-60).join(' '));
const lastSel = async () => (await painted()).split(' | ').filter(t => /^(Mode|Selected): /.test(t)).pop() || '';
let txt = await paintedText();
check(/Controls \(controllers\)/.test(txt) && /Grip: confirm/.test(txt), 'the first item is Controls help: the cheat sheet is on the caption panel');

const tx0 = await P(() => window.__demo.x());
await P(() => window.__xrMock.stick(0, -1));
await sleep(1500);
check(/Duck is walking|The duck is walking/.test(await paintedText()), 'pushing the thumbstick forward: the caption says the duck is walking');
await sleep(2500);
await P(() => window.__xrMock.stick(0, 0));
const tx1 = await P(() => window.__demo.x());
check(tx1 - tx0 > 0.15, `the thumbstick walks the duck forward while the session owns the frame (${(tx1 - tx0).toFixed(3)} m)`);
await sleep(1000);

const next = async () => { await P(() => window.__xrMock.tap('left')); await sleep(400); };
await next();
check(/Mode: Send to a spot/.test(await lastSel()), 'left trigger: next mode, Send to a spot');
await P(() => window.__xrMock.tap('right'));
await sleep(500);
s = await poseNow();
check(Array.isArray(s.spot) && Math.abs(s.spot[1] - 0.19) < 0.05, `right trigger: the duck is sent where the controller points (${s.spot && s.spot.map(v => v.toFixed(2))})`);
check(await P(() => window.__play.gotoState().state === 'running'), 'the approach controller is walking it there');
await P(() => window.__play.stopAll());

await next();
check(/Mode: Plan, then Go/.test(await lastSel()), 'next: Plan, then Go');
await P(() => window.__xrMock.tap('right'));
await sleep(400);
check(await P(() => window.__play.hasGhost()), 'right trigger plans a walk to the pointed spot; the ghost shows it');
await P(() => window.__xrMock.squeeze());
await sleep(500);
check(/Go: the duck is walking the plan/.test(await caps()) && await P(() => window.__play.gotoState().state === 'running'), 'grip confirms: Go');
await P(() => window.__play.stopAll());

await next();
check(/Mode: Pose with your hands/.test(await lastSel()), 'next: Pose with your hands');
await sleep(300);
await P(() => window.__xrMock.headYaw(0.4));
await sleep(500);
s = await poseNow();
check(s.hand && s.hand[7] - home[7] > 0.3, `turning your head turns the ghost duck's head (${s.hand && (s.hand[7] - home[7]).toFixed(2)} rad)`);
await P(() => window.__xrMock.tap('right'));
await sleep(400);
check((await P(() => JSON.parse(localStorage.getItem('studio.poses.v1')).filter(p => /^Hand pose/.test(p.name)).length)) === 2, 'right trigger keeps it as a second hand pose');
await P(() => window.__xrMock.headYaw(0));

await next();
check(/Mode: Safe area/.test(await lastSel()), 'next: Safe area');
await P(() => window.__xrMock.tap('right'));
await sleep(300);
check((await poseNow()).safe.pts.length === 1, 'right trigger adds a corner where the controller points');
await P(() => window.__play.clear());

await next();
check(/Mode: Laser pointer/.test(await lastSel()), 'next: Laser pointer');
await P(() => window.__xrMock.press('right'));
await sleep(600);
check((await poseNow()).laser.on, 'holding the trigger turns the laser dot on where the controller points');
await sleep(3000);
await P(() => window.__xrMock.release('right'));
await sleep(300);
check(!(await poseNow()).laser.on, 'letting go turns it off');

await next();
check(/Mode: Ball/.test(await lastSel()), 'next: Ball');
await P(() => window.__xrMock.tap('right'));
await sleep(300);
const bb = await P(() => window.__play.ballPos());
check(bb && Math.abs(bb[1] - 0.19) < 0.06, `right trigger puts the ball where the controller points (${bb && bb.map(v => v.toFixed(2))})`);
await P(() => window.__xrMock.squeeze());
await sleep(400);
check(/Walking up to the ball|Kicking with the/.test(await caps()), 'grip kicks, walking up to the ball first when it is out of reach');
await P(() => window.__play.stopAll());
await sleep(1000);

await next();
check(/Mode: Talk to the duck/.test(await lastSel()), 'next: Talk to the duck');
await P(() => { window.__speech = 'wow'; });
const nPlayed = await P(() => window.__played.length);
await P(() => window.__xrMock.tap('right'));
await sleep(900);
txt = await paintedText();
check(/Heard: "wow"/.test(txt) && /will react in/.test(txt), 'right trigger listens; the heard words and the countdown show on the caption panel');
await page.waitForFunction(n => window.__played.length === n + 1, { timeout: 15000 }, nPlayed).catch(() => {});
check(await P(n => window.__played.length === n + 1, nPlayed), 'the duck reacts (excited) after the countdown');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
await P(() => window.__xrMock.tap('right'));
await sleep(1200);
await P(() => window.__xrMock.tap('left'));
await sleep(3500);
check(/Cancelled/.test(await caps()) && await P(n => window.__played.length === n + 1, nPlayed), 'any pinch or trigger during the countdown cancels it, and does nothing else');
check(/Mode: Talk to the duck/.test(await lastSel()), 'the cancelling tap did not move the selection');

await next();
check(/Mode: Race track/.test(await lastSel()), 'next: Race track');
await next();
check(/Selected: Wing up \(your pose\)/.test(await lastSel()), 'after the modes come your poses: Wing up');
await page.keyboard.press('r');
await sleep(800);
await P(() => window.__xrMock.tap('right'));
await page.waitForFunction(() => window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
check(await P(() => window.__studio.isPlaying()), 'right trigger plays the saved pose on the practice duck');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});

await page.click('#xr');
await sleep(300);
check(await page.$eval('#xr', b => b.textContent) === 'VR', 'exit ends the session and the button says VR again');
const before = await P(() => window.__demo.x());
await page.keyboard.down('ArrowUp'); await sleep(2500); await page.keyboard.up('ArrowUp');
const after = await P(() => window.__demo.x());
check(after - before > 0.1, `after the session the page loop steps again: the arrow key walks the duck (${(after - before).toFixed(3)} m)`);
check(errors.length === 0, 'no page errors' + (errors.length ? ': ' + errors.slice(0, 3).join(' | ') : ''));
await browser.close();
console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
