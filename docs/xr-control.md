# XR control and play modes for the practice duck

A prototype. It drives the simulated Microduck in the browser, on the flat
page and from inside a headset. It does not drive a real duck.

## What it does today

The sim already had an AR button (site/xr.js): on a browser with WebXR it puts
the practice duck on your real floor with a hit test, or on a virtual floor in
VR. This branch adds control in that session and a set of play modes that work
both in the headset and on the flat page (the Play and XR card, with clicks on
the picture).

**Driving.** The thumbstick on either controller sends the same walk/turn
command as the on-screen stick. With hands, pinch and move your hand: forward
walks, sideways turns. Let go, or let the hand leave the cameras' view, and the
duck stops.

**One list, three gestures.** In the headset everything is one list: Controls
help, the eight modes, your saved Studio poses, then the built-in moves.

| | Hands | Controllers | Flat page |
|---|---|---|---|
| Next mode or item | quick left pinch | left trigger | Mode list |
| Do it, at the spot you point at | quick right pinch | right trigger | click the floor |
| Confirm (Go, Close, Kick, Start, Cancel) | pinch held still about a second | grip | button under the Mode list |
| Walk and turn | pinch and move | thumbstick | keys, on-screen stick |

A pinch held still for between a third of a second and 0.6 s fires nothing,
which is a way to back out. Pointing uses the right hand or controller ray, or
the head's gaze when there is no ray. On a phone in AR, a tap on the right half
of the screen is "do it" and the left half is "next".

**The modes.**

1. **Send to a spot.** Point at the floor and pinch. The duck walks there with
   the sim's existing approach controller (site/approach.js), which says out
   loud when it cannot get there. A ring marks the spot.
2. **Plan, then Go.** Point at the floor to plan a walk, or (on the page) ghost
   the motion being built in the Poses panel. A see-through blue duck acts out
   the plan on your floor, on a loop. Confirm runs it on the practice duck. A
   "send to a real duck" step is shown, disabled, with one line saying why.
3. **Pose with your hands.** Turn your head and the ghost duck turns its head;
   nod and it nods; raise your right hand and it lifts its neck; tilt your
   wrist and it tilts its head. Pinch to keep it: it is saved to the Studio
   pose library as duck-pose/1 and shows up in the Poses panel. On the page,
   drag in the picture (shift-drag for neck and tilt) and press Keep.
4. **Safe area.** Point and pinch at each corner, then confirm to close it. A
   green line shows it on the floor. The duck stops at the edge (the line turns
   red) and can still turn; outside it, only moves back toward the middle are
   allowed. This holds for every source of drive, sequences included. A move
   such as a roll can still carry the duck over the line; after that, only
   driving back in is allowed.
5. **Laser pointer.** Hold the pinch or trigger and point at the floor; the
   duck chases the red dot.
6. **Ball.** The scene's ball (5 cm, 30 g) goes where you point, or in front of
   the left foot. Confirm kicks it with the foot on its side, walking up to it
   first if it is out of reach. The reach was measured in this sim: 10 to 12.5
   cm ahead and 3.5 to 6 cm to the side sends it 35 to 90 cm; 16 cm ahead or
   dead centre, the foot misses.
7. **Talk to the duck.** The duck reacts to what is said. This is a port of
   Duck Studio's DuckReacts (duck-studio PR #101, duck-reacts-v1) in
   site/reacts.mjs: a phrase table with sure and unsure cues, "not", "never"
   and "don't" just before a cue cancel it, two clear feelings at once get
   nothing, and the answer is one of hello, happy, excited, curious, sad or
   none. The level is Off, Only when sure (the default) or Also when unsure,
   kept under the same key as the iPhone app. A neutral sentence gets no
   reaction. A reaction is a head and neck pose on the practice duck (your own
   saved pose of that name first, else the built-in one; the beak is not
   simulated in the browser), after a visible 3 second countdown with Cancel.
   Every reaction ends with one caption line, for example: Your duck looked
   happy, because you said "good duck". On the page: a text box and five
   example sentences. In a headset: right pinch listens for one sentence with
   the browser's speech recognition and shows the words as they are heard;
   any pinch, trigger or grip during the countdown cancels. Without speech
   recognition the caption says so and each pinch tries the next example. The
   chat model set up under Poses can break a tie, only if you tick the box and
   a provider is configured; otherwise nothing leaves the page. Chrome's speech
   recognition itself can send your voice to Google, and the page says so.
   sim/reactscheck.mjs runs the Swift tests' sentences and rules against the
   port and, given the Swift file, diffs the phrase table.
8. **Race track.** Point out three or more gates, then confirm. Drive through
   gate 1 to start the clock, then each gate in order and back to gate 1 for a
   lap time. The next gate is yellow. The best lap is kept for the session.

**Captions.** A panel about a metre in front of you, a little below eye level,
shows in large white text on black what the duck is doing, the mode or the
selected item, and how to use it. It says every change of state (sat down,
stood up, walking, stopped, doing a move, done, fell over, up again), every
mode event (reached the spot, could not get there and why, stopped at the
safe-area edge, kicking with the left foot, lap times) and every message the
page's status line shows. Controls help shows the whole cheat sheet under the
duck's state, so the captions never stop. On the page the same captions show in
a large dark box at the top of the Play and XR card. The panel shrinks its text
to fit rather than cut the mode or hint lines off.

**Physics keeps running.** The session's own frame loop steps the simulation,
since a headset can pause the page's normal frame loop while immersive. If a
browser says it supports AR and then refuses it, the page falls back to VR.

## What it cannot do

- **It cannot reach a real duck.** The page is served over https. A real
  Microduck's robot daemon answers plain http on your home network, and a
  browser will not let an https page call it (mixed content, and private
  network access rules on top). Driving real hardware from XR needs the
  official Microduck app, the desktop Tauri app, or a native app.
- **Speech in a headset is untried.** Whether speech recognition runs inside
  an immersive session on any headset is unknown; the text box and example
  sentences on the page are the fallback.
- **It has not been tried in a headset.** All checks run on a Raspberry Pi in
  headless Chromium with a simulated WebXR session. Whether a given headset
  reports a pinch as a select event, which axes its thumbstick uses, how the
  hand rays point, and whether the caption is the right size are unconfirmed.
- **AR placement happens once.** The duck lands where you first look at the
  floor; to move it, exit and enter again.
- **No Safari on iPhone or iPad.** No WebXR there. Vision Pro Safari has WebXR
  VR only, so the duck stands in a virtual room there, not yours.
- **The approach controller is the sim's own.** It overshoots and sometimes
  gives up on short hops, and says so; that is the robot's walking policy, not
  a bug in the modes.

## How to try it

The page itself has a "Use it in XR" section with step-by-step guides for
Samsung Galaxy XR and other Android XR headsets (Chrome), Meta Quest 3, 3S, Pro
and 2 (Meta Horizon Browser), Pico 4 and 4 Ultra, Apple Vision Pro (Safari, VR
only), Android phones (Chrome AR), desktop Chrome with Meta's Immersive Web
Emulator, and iPhone and iPad (no WebXR). Each covers how to open the page,
which button, which permissions to allow, how the duck is placed, the controls
for hands and controllers, how to exit, and known problems.

Short version: open the page in the headset browser, wait for the duck, press
AR (or VR), allow what the browser asks for, look at the floor. The first item
in the list is Controls help. Exit with the headset's own system button.

## Ideas for Microduck XR control, and where they stand

These are meant to sit next to an official app, not replace it. The app owns
setup, updates and safety; XR is good at showing you where things will happen
in your room before they happen.

1. **Ghost of the plan before the real duck moves.** *Built for the practice
   duck* (Plan, then Go). The real-duck send is the official app's part.
2. **Captions of what the duck is doing and why.** *Built.* Useful for anyone,
   essential if you cannot hear the servos or a voice prompt.
3. **Point and pinch to send the duck to a spot.** *Built*, with the existing
   approach controller and a marker. Gaze works as the pointer when there is
   no hand or controller ray.
4. **Pose by moving your hands.** *Built*: head and right hand to the duck's
   head and neck, as a ghost first, kept into the pose library.
5. **Safe area drawn on the floor.** *Built* for the practice duck. On a real
   duck this belongs in the robot's own runtime, not a browser.

## Wild ideas for a toy robot

Built (in the Play and XR card): laser pointer chase, a ball to kick, a race
track with a lap timer, the duck reacting to what you say, and the safe-area
fence, hand posing and plan ghost above.

Not built:

- Mirror mode: the duck faces you and copies you.
- Conduct it like an orchestra: hand speed sets its walking tempo.
- Stomp to dance, with the beat shown as text.
- Teach a move by acting it out with hand tracking.
- Hide and seek behind your real furniture, using a room scan.
- Pet the duck: a slow hand over its head makes it wiggle.
- It reacts when you clap, with a caption saying it heard a clap.
- Doorbell duck: when a sound you care about happens, it walks to you and the
  caption says what it heard.
- Follow the leader with several ducks.
- Treasure hunt: coins on your real floor against a timer.
- Obstacle course from real things the headset finds.
- Duck yoga: hold the ghost's pose to score.
- Sleepy duck: it sits when the room has been quiet for a while.

## Files

- site/reacts.mjs: the duck reacts to what is said, ported from
  DuckReacts.swift. No DOM.
- site/play.mjs: the play rules (pointing, floor picking, safe area, captions,
  laser, race, hand pose, ghost plan, kick reach). No DOM.
- site/xrinput.mjs: headset input rules (stick, pinch tap, drag, hold, rays).
  No DOM.
- site/playmodes.js: the modes' state and wiring, on the page and in XR.
- site/xrcaption.js: the caption panel, drawn with WebGL.
- site/xr.js: reads controllers, hands and rays each frame.
- site/render.js: floor markers, the see-through ghost duck, floor picking.
- site/sim.js, site/index.html, site/studio.js: the glue, the card, the how-to
  and wild ideas sections, and the pose library hook.
- sim/xrcheck.mjs: every rule above, in node.
- sim/reactscheck.mjs: DuckReactsTests.swift's sentences against the port
  (`DUCKREACTS_SWIFT=path/to/DuckReacts.swift` also diffs the phrase table).
- sim/xrsessioncheck.mjs: every mode on the flat page, then again through a
  pretend WebXR session with two controllers.
