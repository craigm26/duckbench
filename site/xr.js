// WebXR: put the duck on your actual floor.
//
// The renderer is already plain WebGL with an explicit view and projection
// matrix per frame, so an immersive session is mostly a matter of letting the
// headset supply those matrices instead of the chase camera. That is the whole
// reason this was not written with three.js.
//
// AR first, VR as a fallback. `immersive-ar` with hit-testing puts the duck on
// a real surface; `immersive-vr` drops it on a virtual floor for headsets with
// no passthrough. Safari supports neither today, which is why the iOS path in
// this project is a native one.
//
// Input: each frame the session's input sources (controllers, tracked hands,
// transient pointers) are flattened into plain objects and handed to
// `onInput`. The rules for what they mean live in xrinput.mjs, where they can
// be checked without a headset.
import { yawOf } from './xrinput.mjs';
import { forwardOf } from './play.mjs';

export async function xrSupport() {
  if (!navigator.xr) return { ar: false, vr: false, reason: 'no WebXR in this browser' };
  const [ar, vr] = await Promise.all([
    navigator.xr.isSessionSupported('immersive-ar').catch(() => false),
    navigator.xr.isSessionSupported('immersive-vr').catch(() => false),
  ]);
  return { ar, vr, reason: ar || vr ? null : 'no immersive session available' };
}

/**
 * Start a session and drive it.
 *
 * `onFrame({ view, proj, origin })` is called once per eye per frame with the
 * headset's own matrices. `origin` is where the duck should stand — the hit-test
 * result in AR, or a fixed spot ahead of you in VR. `head` is { pos, yaw } of
 * the viewer, for anything that should stay in front of you.
 *
 * `onInput(sources, { now, headYaw, headPos, headQuat, origin })` is called once per frame, before the
 * eyes are drawn; see xrinput.mjs for the shape of `sources`.
 */
export async function startXR({ gl, mode, onFrame, onEnd, step, onInput }) {
  const session = await navigator.xr.requestSession(mode, {
    requiredFeatures: mode === 'immersive-ar' ? ['local-floor'] : ['local-floor'],
    optionalFeatures: mode === 'immersive-ar' ? ['hit-test'] : [],
  });
  await gl.makeXRCompatible();
  session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl) });
  const refSpace = await session.requestReferenceSpace('local-floor');

  // Hit-testing puts the duck where you are looking, once, on the first frame
  // that finds a surface. After that it stays put — a duck that re-anchored
  // every frame would slide around the room.
  let hitSource = null, placed = null;
  if (mode === 'immersive-ar' && session.requestHitTestSource) {
    try {
      const viewer = await session.requestReferenceSpace('viewer');
      hitSource = await session.requestHitTestSource({ space: viewer });
    } catch { /* hit-test is optional; fall back to a fixed spot */ }
  }

  session.addEventListener('end', () => onEnd?.());

  // select and squeeze arrive as events, not as state, so the state is kept
  // here. A hand pinch is a select on every browser that tracks hands.
  const selecting = new Set(), squeezing = new Set();
  session.addEventListener('selectstart', e => selecting.add(e.inputSource));
  session.addEventListener('selectend', e => selecting.delete(e.inputSource));
  session.addEventListener('squeezestart', e => squeezing.add(e.inputSource));
  session.addEventListener('squeezeend', e => squeezing.delete(e.inputSource));
  session.addEventListener('inputsourceschange', e => {
    for (const s of e.removed || []) { selecting.delete(s); squeezing.delete(s); }
  });

  function readSources(xrFrame, head) {
    const out = [];
    for (const src of session.inputSources) {
      let pos = null, quat = null, ray = null;
      const space = src.gripSpace || src.targetRaySpace;
      const p = space && xrFrame.getPose(space, refSpace);
      if (p) {
        pos = [p.transform.position.x, p.transform.position.y, p.transform.position.z];
        const q = p.transform.orientation; quat = { x: q.x, y: q.y, z: q.z, w: q.w };
      }
      const r = src.targetRaySpace && xrFrame.getPose(src.targetRaySpace, refSpace);
      if (r) {
        const t = r.transform;
        ray = { o: [t.position.x, t.position.y, t.position.z], d: forwardOf(t.orientation) };
      }
      let handedness = src.handedness || 'none';
      // A phone in AR reports each finger on the screen as a 'screen' source
      // with no hand. Its side of the screen stands in for a hand: left half
      // is "next", right half is "do". The finger's ray, 30 cm out, moves a
      // few centimetres as the finger slides, so a drag on the glass drives.
      if (src.targetRayMode === 'screen' && ray) {
        const rightX = Math.cos(head.yaw), rightZ = -Math.sin(head.yaw);
        handedness = ray.d[0] * rightX + ray.d[2] * rightZ < 0 ? 'left' : 'right';
        pos = [ray.o[0] + ray.d[0] * 0.3, ray.o[1] + ray.d[1] * 0.3, ray.o[2] + ray.d[2] * 0.3];
      }
      out.push({
        key: src,
        handedness,
        hand: !!src.hand,
        mode: src.targetRayMode,
        axes: src.gamepad ? Array.from(src.gamepad.axes) : null,
        selecting: selecting.has(src),
        squeezing: squeezing.has(src),
        pos, quat, ray,
      });
    }
    return out;
  }

  function frame(t, xrFrame) {
    session.requestAnimationFrame(frame);
    const pose = xrFrame.getViewerPose(refSpace);
    if (!pose) return;

    if (!placed) {
      if (hitSource) {
        const hits = xrFrame.getHitTestResults(hitSource);
        if (hits.length) {
          const p = hits[0].getPose(refSpace);
          placed = [p.transform.position.x, p.transform.position.y, p.transform.position.z];
        }
      } else {
        placed = [0, 0, -0.8];      // a metre or so in front, on the floor
      }
    }

    const o = pose.transform.orientation, hp = pose.transform.position;
    const head = { pos: [hp.x, hp.y, hp.z], yaw: yawOf(o), quat: { x: o.x, y: o.y, z: o.z, w: o.w } };
    onInput?.(readSources(xrFrame, head), {
      now: t, headYaw: head.yaw, headPos: head.pos, headQuat: head.quat,
      origin: placed || [0, 0, -0.8],
    });
    step?.(t);

    const layer = session.renderState.baseLayer;
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    for (const view of pose.views) {
      const vp = layer.getViewport(view);
      gl.viewport(vp.x, vp.y, vp.width, vp.height);
      onFrame({
        view: view.transform.inverse.matrix,
        proj: view.projectionMatrix,
        origin: placed || [0, 0, -0.8],
        head,
      });
    }
  }
  session.requestAnimationFrame(frame);
  return session;
}
