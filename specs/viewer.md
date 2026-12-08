---
code:
  - src/naoqi_viewer/viewer.py
tests:
  - tests/test_viewer.py
---

# Viewer

**Status:** Implemented

## Purpose

The window: it poses the model from a [pose source](source.md) and draws it, with no physics. It runs inside the viewer process ([api.md](api.md)). The mode ([api.md](api.md)) and the scene are parameters; the loop is the same.

## Decided

### Window stack: `mujoco.viewer.launch_passive`

- The built-in passive viewer gives camera controls, rendering options, text overlays and `user_scn` (used for the ghost) for free.
- On macOS, `launch_passive` must run under `mjpython`. [api.md](api.md) starts the viewer process with it, and `viewer.py` assumes it is already there.
- Both side panels start hidden; the standard MuJoCo key toggles them.
- **Camera: free, F12 locks it on the robot.** The window opens with MuJoCo's free camera, so every mouse control works from the start, panning included (right-drag; a tracking camera would ignore it, always looking at the body it follows). It is aimed at the `torso` from the front, slightly to its left (azimuth 150°, elevation −15°, at the robot's `view_distance`: 1.3 m from a NAO, 2.6 m from a Pepper, twice as tall, [model.md](model.md)), so the robot's left is on the watcher's right, which is why the camera pictures are mirrored by default ([cameras.md](cameras.md)). It is aimed once when the window opens, at the torso of the model as it then stands, and its look-at point once more when the first sample poses the model, so it starts on the robot wherever NAOqi puts it; after that the watcher alone moves it. **F12** locks the camera on the robot: a tracking camera on the `torso`, which keeps its distance and angles and follows the robot when it walks (MuJoCo aims it at the torso's subtree centre of mass, the whole robot's) (rotate and zoom still work, panning does not). F12 again, or MuJoCo's Esc, frees it where it is. F12 reads the camera's current type, not a flag of its own, so it stays right after Esc or after MuJoCo's own tracking of another body: tracking anything, F12 frees; free, it locks on the torso.
- **Camera tests**: the fast tier drives `ViewerState.aim_camera` on an `MjvCamera` with a fake source: the first aim is free, at the view's angles and distance, looking at the torso; the first sample moves the look-at point to the posed torso and later samples do not; F12 locks the camera on the torso and F12 again frees it, from tracking any body (after Esc, from free). That a free camera pans and a tracking one does not is MuJoCo's, checked by hand with the window, as its keys are.
- **Window title**: the passive viewer has no title argument; it titles its window `MuJoCo : <model name>`. The title is therefore set when the world is compiled, through `load_world(..., name=...)` ([model.md](model.md)); [api.md](api.md) passes `naoqi-viewer · <mode> · <url>`.
- **Double-click on a touch sensor** touches it (Touch by double-click, below); a double-click anywhere else keeps MuJoCo's meaning.
- **Keys**: every letter and digit is already a MuJoCo viewer shortcut, and keys reach both MuJoCo and naoqi-viewer's `key_callback`, so naoqi-viewer only uses function keys MuJoCo leaves free (F8 and up): F9 for the status overlay, F10 for the camera pictures, F11 to mirror them, F12 to lock the camera on the robot. The people markers have no key: the `people_display` flag alone turns them on ([people.md](people.md)).

### Loop

`run(model, source, *, ghost=False, attribution=None, cameras=None, cameras_mirror=True, people=None, shell=None, on_frame=None, on_touch=None, stop=None)` runs until the window closes or `stop` (a `threading.Event`) is set:

1. `sample = source.latest()`; if its `seq` is new, `PoseWriter.apply` writes it into `data` (which runs `mj_kinematics` and `mj_camlight`), then `mj_comPos` gives the bodies' subtree centres of mass, which a tracking camera follows (without it, F12's camera would look at the world's origin). With a `shell` painter, the shell colour follows `source.info` (Shell colour, below).
2. Aim the window camera (`ViewerState.aim_camera(handle.cam)`, under `handle.lock()`: the first aim, the re-aim at the first sample, an F12 switch). Read MuJoCo's selection for a double-click on a touch sensor, calling `on_touch` for it, then update the ghost, the overlay, with a `cameras` source the camera pictures, with a `people` source the people markers, and the flash of a touched zone (below).
3. Call `on_frame(model, data, sample)` if given, where `sample` is the sample the model is posed with (`None` before the first). The viewer process ([api.md](api.md)) uses this hook to serve camera renders between frames, on the thread that owns the window.
4. `handle.sync()`, then sleep to the next 1/60 s tick (ticks on a fixed schedule, as in [source.md](source.md)).

Steps 1 and 2 live in a `ViewerState` class (posing, shell colour, overlay texts, ghost geoms, camera pictures, people markers, touches, key handling, the window camera's aim) that works without a window: the fast tests drive it offscreen with a fake `PoseSource` and an `MjvScene`. `run` only wires it to `launch_passive`, and is tested in the live tier.

`mj_step` is never called: the pose comes only from the source.

### Headless loop

`run_headless(model, source, *, shell=None, on_frame=None, stop=None)` is the loop of a headless viewer ([api.md](api.md), Headless). It runs until `stop` is set, which is the only way out because there is no window. Each tick it calls `ViewerState.update()` (step 1), then `on_frame` (step 3), then sleeps to the next 1/60 s tick (step 4, without `sync`). There is no overlay and no ghost (step 2), and no key handling or touch: there is no window to click. Everything else is shared with `run` through `ViewerState`, so a pose reaches a camera frame the same way in both loops.

`viewer.py` imports `mujoco.viewer` (and through it GLFW) inside `run` only, so a headless viewer process never loads the window stack.

### Status overlay (top-left)

- Lines: target and URL (`naoqi-sim tcp://127.0.0.1:9559`), NAOqi version, the robot (`robot NAO V5 · RedP185C`: `TargetInfo.robot` and the colour the robot names, either left out when unknown, `unknown` when both are; [source.md](source.md)), update rate (`source.rate()`, Hz), and data age in ms. Before the first connection (`source.info` is `None`, only when the config names the robot, [api.md](api.md), "Which robot") the first line reads `connecting tcp://…`. When the robot NAOqi names is another than the one drawn (`robot_for_type(info.robot_type)` is a robot other than the model's), one more line follows the robot's: `connected to a Pepper; this window draws a NAO, reopen the viewer` (or the other way round). With the camera display on, two more lines, `top camera` and `bottom camera`, give each image's age (`NO IMAGE`, an age in ms, or `STALE`; [cameras.md](cameras.md)). With the people display on, one more, `people: 2 (1 visible)`, `people: none`, `NO DATA` or `STALE` ([people.md](people.md)).
- When the data age passes 500 ms, or before the first sample, the data-age line reads `STALE` (or `NO DATA`). The robot stays in its last pose.
- Shown with `handle.set_texts`, which takes plain text with no per-line color, so the `STALE` text is the stale marker. `F9` toggles the overlay.

### Shell colour (`shell` given)

With the NAO's Aldebaran meshes loaded, the viewer process hands both loops a `ShellPainter` ([meshes.md](meshes.md)), already painted `light-grey`. Each tick `ViewerState.update()` works out `shell_color(info.robot_color, info.robot_version)` (`light-grey` while `source.info` is `None`) and paints it when it differs from the last one, which happens on the first connection and on a reconnection to another robot. The window then uploads the painted textures again with `handle.update_texture`, outside `handle.lock()` (it waits for the render thread, which needs that lock), as it does with the camera pictures. The headless loop only paints: its offscreen renderers notice the painter's `version` ([api.md](api.md)). Without a painter (placeholder visuals, or a Pepper, whose shell is white) nothing is coloured. The fast tests drive it through `ViewerState` with a fake source whose `info` changes.

### Ghost (`ghost=True`)

**What it is for.** NAOqi reports two sets of joint angles: the *measured* ones, read from the joint sensors (`getAngles(..., True)`), which the viewer always draws, and the *commanded* ones, where the motors were told to go (`getAngles(..., False)`). The ghost is a translucent copy of the robot in the commanded pose, drawn over the measured one. Where the two agree the robot is doing what it was asked, and no ghost shows. Where they differ, the ghost shows where a part is trying to go, and the robot where it actually is. That points at:

- a limb blocked by an obstacle or by the robot's own body;
- joints with stiffness off, which don't follow their commands;
- a joint lagging behind during a fast movement;
- a weak or overheating motor that can't hold its target.

It is off by default: it costs one more NAOqi call per poll, and when nothing is wrong it shows nothing. It is turned on with `"ghost": true` in the viewer's config ([config.md](config.md)), for `NaoqiViewer` ([api.md](api.md)) as for `naoqi-viewer view --config` ([cli.md](cli.md)).

**How it is drawn.**

- Needs a source built with `commanded=True`. A second `MjData` is posed from `sample.commanded` with the same torso pose.
- Its geoms are added to `handle.user_scn` each frame with `mjv_addGeoms`, limited to the robot's visual geoms (group 1, dynamic bodies), recolored translucent (alpha 0.3, one flat color) so the gap between commanded and measured angles shows at a glance. Only bodies whose commanded pose is off from the measured one (by more than 1 mm or about 0.5°) are drawn: a ghost laid exactly over the robot would only tint it. A sample without `commanded` draws no ghost.

### Camera pictures (top-right, `cameras` given)

With `cameras_display: true` in the config, the viewer process hands `run` a `CameraSource` ([cameras.md](cameras.md)), and the window shows the two head cameras as NAOqi serves them: two 4:3 pictures stacked in the top-right corner, top camera above bottom camera, drawn with `handle.set_images` from the window loop's thread, outside `handle.lock()`. `ViewerState.pictures(viewport)` computes what to draw (the rectangles from `picture_rects`, the images resampled to them, a dark placeholder before a camera's first image) and reports whether anything changed since the last call, so the loop calls `set_images` only then. F10 hides and shows them (`clear_images` when hidden). They start mirrored left to right unless `cameras_mirror` is off, and F11 switches the mirroring, with `(mirrored)` on their status lines while it is on. The layout, the status lines, the staleness rule and the tests are [cameras.md](cameras.md)'s; this spec only places the step in the loop. The headless loop has no pictures, and the config refuses the combination.

### People markers (`people` given)

With `people_display: true` in the config, the viewer process hands `run` a `PeopleSource` ([people.md](people.md)), and each frame `ViewerState` adds one labelled sphere per person NAOqi lists to `handle.user_scn`, after the ghost's geoms, at the person's `PositionInWorldFrame`: yellow for a visible person, grey for one NAOqi tracks without seeing. `user_scn` is the window's alone, so the camera renders never contain a marker. A stale `People` draws nothing. The colours, sizes, staleness rule and tests are [people.md](people.md)'s; this spec only places the step in the loop. The headless loop has no markers, and the config refuses the combination.

### Touch by double-click (`on_touch` given)

A robot senses touch in the places its model's touch zones mark, 14 on a NAO and 8 on a Pepper ([model.md](model.md), Touch zones and The robots). In the window, a double-click on one of them touches it: the window says which sensor was touched, and the caller decides what a touch does. naoqi-viewer never writes to NAOqi ([source.md](source.md): it only reads), so on naoqi-sim the touch input turns the event into the sensor's ALMemory key, and in mirror mode on a real robot nothing is written unless the caller does it.

- **Why a double-click.** MuJoCo's passive viewer hands Python its keys (`key_callback`) and nothing of the mouse: its clicks stay in its own window code. What a click leaves that Python can read is the selection: a double-click selects the body under the cursor, and the viewer records the selected body and the point clicked on it, in the body's frame (`handle.perturb.select`, `handle.perturb.localpos`), when the window syncs. A single click selects nothing (the left button rotates the view), so it cannot be seen without replacing MuJoCo's mouse handling, which would break its camera controls. A double-click is also deliberate: dragging to rotate the view never touches the robot.
- **From a selection to a sensor**: `touch_zone_at(model, data, body, point)` ([model.md](model.md), Touch zones) takes the selected body and the clicked point, and answers the zone it lands on, or `None`. The clicked point is on whatever the window draws (the placeholder's touch parts, which the zones cover a hair larger, or Aldebaran's meshes, which the zones are moved onto): it lands on a zone when it lies inside the zone's shape grown by `TOUCH_MARGIN` (5 mm) on every side; when it lies inside more than one, the nearest centre (in the zone's own scale) wins. A double-click elsewhere on the robot (its arm, its cheek), on a prop or on the floor names no zone and keeps MuJoCo's meaning: the body stays selected.
- **One touch per double-click.** `ViewerState.take_touch(perturb, now)`, called with the window's perturbation under `handle.lock()` each tick, compares the selection with the last one it saw (the body and the point): a new selection on a zone is a touch. It then clears the selection (`perturb.select = 0`), so a second double-click on the same zone is a second touch, and returns the zone. `run` calls `on_touch(zone)` with it, outside the lock. The window holds nothing: a touch is an instant, and how long it lasts is the caller's to decide (naoqi-sim taps the sensor for 0.2 s).
- **The flash**: the touched zone is drawn in `handle.user_scn` for `TOUCH_FLASH` (0.3 s) after the touch, in its own shape and pose and in an opaque touch colour (`TOUCH_FLASH_RGBA`), after the ghost and the people markers, so the person who clicked sees what they touched. Like the other `user_scn` geoms it is the window's only: a camera render never shows it.
- The chest button is a zone of the model like the others, so a double-click on it is a touch too; a caller that has no such sensor ignores it (naoqi-sim does).
- **Tests**: the fast tier drives `ViewerState.take_touch` with an `MjvPerturb` set as a double-click sets it, on the posed model offscreen: a point on each zone names that zone and clears the selection, a second identical double-click is a second touch, a point on the arm, a prop or the floor is none and keeps the selection, the flash is drawn for 0.3 s and then not; `touch_zone_at` itself in [model.md](model.md). The window's own double-click needs a display and a hand: it is checked by hand, as the window's keys are.

### Attribution overlay (bottom-right)

- Text: `<robot> meshes © Aldebaran, CC BY-NC-ND 4.0`, the robot drawn (`NAO meshes © Aldebaran, CC BY-NC-ND 4.0`, `Pepper meshes © Aldebaran, CC BY-NC-ND 4.0`).
- Shown whenever the world is loaded with Aldebaran's meshes (`variant` `aldebaran`, [model.md](model.md)), passed as `attribution`; never shown with the placeholder visuals. It has no toggle: the license asks for attribution, and it takes little room.
- naoqi-viewer records no video in v1, so there is no recording case to handle.

## Open questions

1. ~~**Touch input**~~: settled Dec 3, 2026: a double-click on a touch zone is a `touch` event to the caller (Touch by double-click, above; [api.md](api.md), Events). Holding a sensor, or several, from the window is not designed: the window has no buttons, and naoqi-sim's controls page does it.
