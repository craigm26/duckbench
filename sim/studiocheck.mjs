// Studio's pose panel, end to end in a real browser.
//
//   node sim/studiocheck.mjs [url] [screenshot.png]
//
// Poses the duck (a key and a handle drag), keeps it, mirrors it, checks the
// kept file is duck-pose/1 with every joint by name, builds a two-pose motion,
// runs it on the practice duck and checks the duck stays up, and checks the
// .duckintent it would download has 14 joints a frame. Exit 1 on any failure.
import puppeteer from 'puppeteer-core';

const URL_ = (process.argv[2] || 'http://127.0.0.1:8765/') + '?v=' + Date.now();
const SHOT = process.argv[3] || null;
const browser = await puppeteer.launch({
  executablePath: '/usr/bin/chromium', headless: 'new',
  args: ['--no-sandbox', '--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
});
const page = await browser.newPage();
await page.setViewport({ width: 1400, height: 950 });
const errors = [];
page.on('pageerror', e => errors.push('pageerror: ' + e.message));
page.on('console', m => { if (m.type() === 'error') errors.push('console: ' + m.text()); });
const fail = [];
const check = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) fail.push(what); };
const sleep = ms => new Promise(r => setTimeout(r, ms));

await page.goto(URL_, { waitUntil: 'domcontentloaded', timeout: 120000 });
await page.waitForFunction(() => document.body.classList.contains('ready'), { timeout: 240000 });
await page.waitForFunction(() => !document.getElementById('studioCard').hidden, { timeout: 30000 });
check(true, 'page ready, Poses card shown');
await page.evaluate(() => localStorage.removeItem('studio.poses.v1'));

// pose
await page.click('#poseStart');
await page.waitForFunction(() => !document.getElementById('poseEditor').hidden, { timeout: 60000 });
check(await page.evaluate(() => window.__studio.isPosing()), 'posing mode on');
await page.select('#poseJoint', '5');                 // neck
await page.focus('#poseStart').catch(() => {});
await page.evaluate(() => document.activeElement && document.activeElement.blur());
for (let i = 0; i < 4; i++) await page.keyboard.down('Shift'), await page.keyboard.press('ArrowUp'), await page.keyboard.up('Shift');
const neck = await page.$eval('#poseNum', el => +el.value);
check(neck === 20, `Shift+Up four times raises the neck 20 degrees (got ${neck})`);
await sleep(300);
const handles = await page.$$('.studio-handle');
check(handles.length === 14, `14 joint handles over the picture (got ${handles.length})`);
const visible = await page.$$eval('.studio-handle', bs => bs.filter(b => !b.hidden).length);
check(visible >= 10, `most handles on screen (${visible})`);
// drag the left knee handle (policy joint 3) upward 40 px
const knee = handles[3];
const box = await knee.boundingBox();
if (box) {
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2 - 40, { steps: 8 });
  await page.mouse.up();
}
const kneeDeg = await page.$eval('#poseNum', el => +el.value);
check(box && Math.abs(kneeDeg - 20) <= 2, `dragging the knee dot up 40 px moves it about 20 degrees (got ${kneeDeg})`);
check((await page.$eval('#poseJoint', el => el.value)) === '3', 'the dragged joint is selected');
await page.$eval('#poseName', el => { el.value = 'Wing up'; });
await page.$eval('#poseAbout', el => { el.value = 'for greetings'; });
if (SHOT) await page.screenshot({ path: SHOT.replace(/\.png$/, '-posing.png') });
await page.click('#poseKeep');
await sleep(200);

let kept = await page.evaluate(() => JSON.parse(localStorage.getItem('studio.poses.v1') || '[]'));
check(kept.length === 1 && kept[0].name === 'Wing up', 'the pose is kept under its name');
const p = kept[0] || {};
check(p.format === 'duck-pose/1' && p.units === 'radians', 'kept as duck-pose/1, radians');
check(p.angles && Object.keys(p.angles).length === 15 && p.angles.mouth === 0, 'all 15 joints by name, beak at rest');
check(p.angles && Math.abs(p.angles.neck_pitch - (0.3491 + 20 * Math.PI / 180)) < 1e-3, 'the neck angle in the file is standing + 20 degrees');
check(!(await page.evaluate(() => window.__studio.isPosing())), 'keeping leaves posing mode');
check(await page.$eval('#poseEditor', el => getComputedStyle(el).display === 'none'), 'the pose editor is off screen after keeping');

// mirror
await page.click('.studio-pose .mini[title="Keep a mirrored copy"]');
kept = await page.evaluate(() => JSON.parse(localStorage.getItem('studio.poses.v1') || '[]'));
const m = kept.find(x => x.name === 'Wing up mirrored');
check(!!m, 'mirror keeps a second pose');
check(m && Math.abs(m.angles.right_knee + p.angles.left_knee) < 1e-9, 'the mirror puts the left knee on the right, sign flipped');

// motion
const plus = await page.$$('.studio-pose .mini[title="Add to the motion"]');
await plus[1].click(); await plus[0].click();
check((await page.$$('#motionList li')).length === 2, 'two poses in the motion');
const intent = await page.evaluate(() => {
  let captured = null;
  const orig = URL.createObjectURL;
  URL.createObjectURL = b => { captured = b; return orig.call(URL, b); };
  document.getElementById('motionSave').click();
  URL.createObjectURL = orig;
  return captured ? captured.text() : null;
});
const file = intent ? JSON.parse(intent) : {};
if (process.env.STUDIO_OUT) {
  const fs = await import('node:fs');
  fs.writeFileSync(process.env.STUDIO_OUT + '/browser.duckpose', JSON.stringify(p));
  fs.writeFileSync(process.env.STUDIO_OUT + '/browser.duckintent', intent || '');
}
check(file.format === 'duck-intent/2' && file.hz === 50, 'the motion downloads as duck-intent/2 at 50 Hz');
check(Array.isArray(file.frames) && file.frames.length > 50 && file.frames.every(f => f.length === 14), `every frame has 14 joints (${file.frames && file.frames.length} frames)`);
await page.click('#motionRun');
await page.waitForFunction(() => window.__studio.isPlaying(), { timeout: 60000 }).catch(() => {});
check(await page.evaluate(() => window.__studio.isPlaying()), 'the motion plays on the practice duck');
await sleep(2500);
if (SHOT) await page.screenshot({ path: SHOT });
await page.waitForFunction(() => !window.__studio.isPlaying(), { timeout: 60000 }).catch(() => {});
const hud = await page.$eval('#hud', el => el.textContent);
const h = +(hud.match(/height ([\d.]+)/) || [])[1];
check(h > 0.08, `the duck is still standing after the motion (height ${h} m)`);

check(errors.length === 0, 'no page errors' + (errors.length ? ': ' + errors.join(' | ') : ''));
await browser.close();
console.log(fail.length ? `\n${fail.length} FAILED` : '\nALL PASSED');
process.exit(fail.length ? 1 : 0);
