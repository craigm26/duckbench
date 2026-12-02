# XR control for the practice duck

A prototype. It drives the simulated Microduck in the browser from inside a
headset. It does not drive a real duck.

## What it does today

The sim already had an AR button (site/xr.js): on a browser with WebXR it puts
the practice duck on your real floor with a hit test, or on a virtual floor in
VR. This branch adds control while you are in that session.

- **Walk and turn.** The thumbstick on either controller sends the same
  walk/turn command as the on-screen stick, with the same dead band and the
  same speeds for legs and skates. With hand tracking, pinch and move your hand:
  forward walks the duck forward, sideways turns it. The direction is measured
  from where your head faced when the pinch began. Let go and the duck stops.
  If the hand leaves the cameras' view mid-pinch, the duck also stops.
- **Do a pose or a move.** A short right pinch (or right trigger) does the
  selected item. A short left pinch, left trigger, or grip button selects the
  next one. The list is your saved poses from the Studio panel first, then the
  built-in moves (sit, kicks, step up and so on). A saved pose plays as go
  there, hold, come back to standing, on the standing policy, the same way the
  Studio runs a motion.
- **Captions.** A panel about a metre in front of you, a little below eye
  level, shows in large white text on black: what the duck is doing, what is
  selected, and how to use the controls. Every message the flat page shows in
  its status line ("walking there first", "the duck is busy") appears here too,
  because a headset session has no page to read. The panel stays put while you
  look around a little and follows once you turn more than about 30 degrees.
- **Physics keeps running.** The session's own frame loop now steps the
  simulation, since a headset can pause the page's normal frame loop while
  immersive.

The input rules are plain functions in site/xrinput.mjs. sim/xrcheck.mjs tests
them in node. sim/xrsessioncheck.mjs runs the page in headless Chromium with a
pretend WebXR session and one pretend controller pair, and checks that the
stick walks the duck, a tap plays a saved pose, and the caption says so.

## What it cannot do

- **It cannot reach a real duck.** The page is served over https. A real
  Microduck's robot daemon answers plain http on your LAN, and a browser will
  not let an https page call it (mixed content, and private network access
  rules on top). Driving real hardware from XR needs the desktop Tauri app, a
  native app, or the official Microduck app once it ships. This is the
  practice duck only.
- **It has not been tried in a headset.** All checks run on a Raspberry Pi with
  a simulated session. Whether a given headset reports a pinch as a select
  event, which axes its thumbstick uses, and whether the caption is the right
  size are all unconfirmed.
- **No Safari.** Safari has no WebXR, so iPhone, iPad and Vision Pro Safari
  show no AR button.
- **No hand gestures beyond pinch.** No pointing, no grabbing the duck, no
  gaze targeting.

## How to try it

Open the preview link in the headset browser. Save a pose or two first in the
Poses panel if you want them in the list (on the same device, since poses live
in that browser's storage).

**Android XR (Galaxy XR, Chrome).** Open the link in Chrome. Press the AR
button at the top of the picture. Look at the floor until the duck appears.
Hands: pinch with the right hand to do the selected item, pinch with the left
to move to the next, pinch and push your hand forward to walk. To leave, use the
headset's own exit control; the page button is out of reach inside the session.

**Meta Quest (Quest Browser).** Same link, same AR button (passthrough) or VR
button on older headsets. Controllers: thumbstick walks and turns, right
trigger does the selected item, left trigger or grip selects the next. Hand
tracking works the same as on Android XR.

## Ideas for Microduck XR control

These are meant to sit next to an official app, not replace it. The app owns
setup, updates and safety; XR is good at showing you where things will happen
in your room before they happen.

1. **Ghost of the plan before the real duck moves.** Run the planned walk or
   motion on the practice duck as a see-through ghost on your floor, then press
   once to send it to the real duck. Catches "that will walk into the chair
   leg" before it does. *Partly tried:* the practice duck already walks on your
   floor in AR; the ghost-then-confirm step and the real-duck link are untried.
2. **Captions of what the duck is doing and why.** Every state change in
   words, in the headset, at a size you can read without leaning in: "sitting
   down", "battery low, stopping", "lost footing, standing back up". Useful for
   anyone, essential if you cannot hear the servos or a voice prompt. *Tried*
   here for the practice duck's status messages.
3. **Look at a spot, pinch to send the duck there.** Gaze or a hand ray picks a
   point on the floor; the duck walks to it with the approach controller the
   sim already uses for staging moves. Easier than steering with a stick when
   the duck is across the room. *Untried.*
4. **Pose by moving your own hands.** Map wrist and head pose to the duck's
   head and neck in real time, with the result shown as a ghost first. A quick
   way to make expressive head poses for the Studio pose library. *Untried.*
5. **Safe area drawn on the floor.** Trace the area the duck may walk in by
   pointing at the floor, see it as a line, and have both the practice duck and
   (through the official app) the real one refuse to leave it. *Untried.*

## Files

- site/xrinput.mjs: input rules, selection, caption text (no DOM)
- site/xrcaption.js: the caption panel, drawn with WebGL
- site/xr.js: reads controllers and hands each frame
- site/sim.js: the wiring, and the session stepping the physics
- sim/xrcheck.mjs, sim/xrsessioncheck.mjs: the checks
