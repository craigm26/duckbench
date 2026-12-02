// The in-headset control wiring, in a real browser with a pretend headset.
//
//   node sim/xrsessioncheck.mjs [url]
//
// Headless Chromium has no headset, so this stands in a small fake WebXR
// (navigator.xr, a session, an XRWebGLLayer, one right-hand controller) and
// drives the page through it: the VR button starts a session, the thumbstick
// walks the duck, a trigger tap plays the saved pose, a left tap moves the
// selection, and the caption text painted for the headset says each of those.
// It checks the wiring only. Whether a real headset fires the same events, and
// whether the caption is readable in one, is not something this can tell.
// Exit 1 on any failure.
import puppeteer from 'puppeteer-core';

const URL_ = (process.argv[2] || 'http://127.0.0.1:8765/') + '?demo=1&v=' + Date.now();
const browser = await puppeteer.launch({
  executablePath: '/usr/bin/chromium', headless: 'new',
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

  const ctrl = { handedness: 'right', targetRayMode: 'tracked-pointer', gripSpace: { g: 'right' }, targetRaySpace: {},
                 gamepad: { axes: [0, 0, 0, 0], buttons: [] }, hand: null };
  const left = { handedness: 'left', targetRayMode: 'tracked-pointer', gripSpace: { g: 'left' }, targetRaySpace: {},
                 gamepad: { axes: [0, 0, 0, 0], buttons: [] }, hand: null };
  let session = null;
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
            transform: { position: { x: 0, y: 1.6, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
            views: [{ transform: { inverse: { matrix: new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,-1.6,0,1]) } },
                      projectionMatrix: persp(1.2, 1, 0.05, 20) }],
          }),
          getPose: s => ({ transform: { position: s.g === 'left' ? { x: -0.2, y: 1.2, z: -0.3 } : { x: 0.2, y: 1.2, z: -0.3 } } }),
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
  window.__xrMock = {
    stick(x, y) { ctrl.gamepad.axes = [0, 0, x, y]; },
    tap(which = 'right') { const s = which === 'left' ? left : ctrl; fire('selectstart', s); setTimeout(() => fire('selectend', s), 80); },
    squeeze() { fire('squeezestart', ctrl); setTimeout(() => fire('squeezeend', ctrl), 80); },
    active: () => !!session && !session.ended,
  };
});

await page.goto(URL_, { waitUntil: 'domcontentloaded', timeout: 120000 });
await page.waitForFunction(() => document.body.classList.contains('ready'), { timeout: 240000 });
await page.evaluate(() => {
  const s = window.__studio, angles = {};
  s.allNames().forEach((n, i) => { angles[n] = s.allHome()[i]; });
  angles.neck_pitch += 20 * Math.PI / 180;
  localStorage.setItem('studio.poses.v1', JSON.stringify([{ format: 'duck-pose/1', id: 'A', name: 'Wing up', about: '', units: 'radians', angles, madeAt: 0, source: { kind: 'posed' } }]));
});
const btn = await page.$eval('#xr', b => ({ hidden: b.hidden, text: b.textContent }));
check(!btn.hidden && btn.text === 'VR', `the VR button shows when only immersive-vr is offered (${btn.text})`);

await page.click('#xr');
await page.waitForFunction(() => document.getElementById('xr').textContent === 'exit', { timeout: 20000 }).catch(() => {});
check(await page.evaluate(() => window.__xrMock.active()), 'a session starts and the button says exit');
await sleep(800);
const painted = () => page.evaluate(() => window.__painted.slice(-40).join(' | '));
let txt = await painted();
check(/Selected: Wing up \(your pose\)/.test(txt), 'the caption shows the saved pose selected first');
check(/Trigger: do it/.test(txt), 'the caption shows controller hints');

const x0 = await page.evaluate(() => window.__demo.x());
await page.evaluate(() => window.__xrMock.stick(0, -1));
await sleep(1200);
txt = await painted();
check(/Duck is walking forward/.test(txt), 'pushing the thumbstick forward: the caption says "walking forward"');
await sleep(2500);
await page.evaluate(() => window.__xrMock.stick(0, 0));
const x1 = await page.evaluate(() => window.__demo.x());
check(x1 - x0 > 0.15, `the thumbstick walks the duck forward while the session owns the frame (${(x1 - x0).toFixed(3)} m)`);
await sleep(1500);

await page.evaluate(() => window.__xrMock.tap('right'));
await page.waitForFunction(() => window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});
check(await page.evaluate(() => window.__studio.isPlaying()), 'a right trigger tap plays the saved pose on the practice duck');
txt = await painted();
check(/Doing: Wing up/.test(txt), 'the caption says "Doing: Wing up"');
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 30000 }).catch(() => {});

await page.evaluate(() => window.__xrMock.tap('left'));
await sleep(500);
txt = await painted();
check(/Selected: (?!Wing up)/.test(txt.split(' | ').filter(t => t.startsWith('Selected:')).pop() || ''), 'a left tap moves the selection to the next item');
await page.evaluate(() => window.__xrMock.squeeze());
await sleep(500);
const sels = (await painted()).split(' | ').filter(t => t.startsWith('Selected:'));
check(new Set(sels).size >= 2, `squeeze moves it again (${[...new Set(sels)].slice(-2).join(' -> ')})`);

await page.click('#xr');
await sleep(300);
check(await page.$eval('#xr', b => b.textContent) === 'VR', 'exit ends the session and the button says VR again');
const before = await page.evaluate(() => window.__demo.x());
await page.keyboard.down('ArrowUp'); await sleep(2500); await page.keyboard.up('ArrowUp');
const after = await page.evaluate(() => window.__demo.x());
check(after - before > 0.1, `after the session the page loop steps again: the arrow key walks the duck (${(after - before).toFixed(3)} m)`);
check(errors.length === 0, 'no page errors' + (errors.length ? ': ' + errors.slice(0, 3).join(' | ') : ''));
await browser.close();
console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
