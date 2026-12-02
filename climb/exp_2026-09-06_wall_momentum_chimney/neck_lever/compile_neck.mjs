// Compile scene_physics.xml with the neck_pitch link shortened. Run from sim/.
import load from 'mujoco'; import fs from 'node:fs'; import crypto from 'node:crypto';
const mj = await load();
try { mj.FS.mkdir('/assets'); } catch {}
for (const f of fs.readdirSync('assets')) mj.FS.writeFile('/assets/' + f, fs.readFileSync('assets/' + f));
const xml0 = fs.readFileSync('scene_physics.xml', 'utf8');
const NEEDLE = '<body name="neck_pitch" pos="0 -0.05 -0"';
if (!xml0.includes(NEEDLE)) throw new Error('neck_pitch line not found');
for (const mm of (process.env.NECKS || '50,40,30,20').split(',').map(Number)) {
  const xml = xml0.replace(NEEDLE, `<body name="neck_pitch" pos="0 -${(mm / 1000).toFixed(3)} -0"`);
  mj.FS.writeFile('/scene.xml', xml);
  const model = mj.MjModel.mj_loadXML('/scene.xml');
  mj.mj_saveModel(model, '/v.mjb', null);
  const bytes = Buffer.from(mj.FS.readFile('/v.mjb'));
  const dir = `${process.env.S}/plant_neck${mm}`; fs.mkdirSync(dir, { recursive: true });
  fs.writeFileSync(`${dir}/scene.mjb`, bytes);
  for (const f of ['duckkit-constants.json', 'BEST_alpha_stand.onnx']) { try { fs.unlinkSync(`${dir}/${f}`); } catch {} fs.symlinkSync(`${process.cwd()}/${f}`, `${dir}/${f}`); }
  console.log(`neck ${mm} mm -> ${dir}/scene.mjb sha ${crypto.createHash('sha256').update(bytes).digest('hex').slice(0, 16)} nq ${model.nq} ngeom ${model.ngeom}`);
}
