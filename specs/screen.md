---
code:
  - src/naoqi_viewer/screen.py
  - src/naoqi_viewer/models/pepper.xml
  - src/naoqi_viewer/model.py
  - src/naoqi_viewer/viewer.py
  - src/naoqi_viewer/viewer_process.py
  - src/naoqi_viewer/client.py
tests:
  - tests/test_screen.py
  - tests/test_viewer_process.py
  - tests/test_client.py
  - tests/test_model.py
  - tests/test_meshes.py
---

# The robot's screen

**Status:** Implemented

## Purpose

A Pepper has a tablet on its chest, and what it shows is a large part of what a person sees of the robot. In sim mode the caller owns that tablet: naoqi-sim runs it as a browser of its own (its `tablet.md`), which a person watches and touches in a browser tab. The window would otherwise draw a dark rectangle where the robot shows its page, its idle screen or a video. This spec has the caller send pictures of its tablet's screen and the window paint them on the robot's own tablet, so the window shows what the robot shows: in demos, in recordings, and to the person watching the robot move.

It is for looking at, not for touching: the screen is a quarter of the window's height at best. The caller's own viewer stays where a person touches the tablet.

## Decided

### Either mode, the window only

- **The picture is always the caller's.** naoqi-viewer never reads a tablet: a real robot's offers no picture of itself to NAOqi's clients (on a Pepper 2.5, only `adb shell screencap` through the head, a few megabytes a picture on the tablet's slow processor, which would slow the tablet the robot is using). In sim mode the caller sends its simulated tablet's screen (naoqi-sim does); in mirror mode a client of a real robot may send what it chooses to show there (an application's rendering of what it displays, a still), and the window paints it the same way.
- **The window only.** The head cameras cannot see their own robot's chest, so the offscreen renders (`camera_frame`) never need the picture; a headless viewer takes the pictures and drops them (`shown: false`), so its caller needs no special case.
- **A Pepper only.** A NAO has no tablet: its model has no screen, and the pictures are dropped the same way.

### The model: a display over either tablet

- `pepper.xml` has the tablet's display: the box `tablet_display`, in its own class `pepper_display` (geom group 2, no contact), with the material `pepper_display` over the texture `tablet_screen`, 640 × 400 RGB (half the tablet's 1280 × 800), dark until a picture comes, self-lit (`emission` 1, no specular) as a screen is. Its size is a Pepper's screen, 10.1 inches, 21.7 × 13.6 cm, inside the tablet's frame.
- **Kept with either visual.** Aldebaran's meshes replace the visual class `pepper_visual` ([meshes.md](meshes.md)); the display's class is not that class, as the touch zones' is not, so it stays with the meshes.
- **Laid on the tablet that is drawn** (`fit_display`, after every `load_world`): Aldebaran's tablet is not the placeholder's (tilted more, a few millimetres further out). A 9 × 9 grid of rays across the display's face, from 5 cm in front of it, finds the surface of its body's visuals (group 1) behind it; the plane those points fit is the display's tilt (its turn about its normal is kept), and its back is set 0.3 mm in front of the foremost of them, so no bulge of the tablet's frame shows through. With fewer than 12 hits the display stays where the model puts it. Group 2 is not in the rays' groups, so the display never finds itself.

### Sending pictures

- **`NaoqiViewer.set_screen(image) -> bool`**, in either mode: RGB, `(height, width, 3)` uint8, row 0 at the top, any size up to 4096 a side. Answers whether it is shown (`False` without a screen or a window).
- **One op**, `screen {shape}` with the picture's bytes as the request's payload (requests carried none before), answered `{shown}` as soon as the picture is queued.
- **The newest picture wins.** The viewer process scales it to the texture (nearest neighbour, as the camera pictures) and keeps it; the window's next frame writes it into the model's texture and uploads that texture again, outside the viewer's lock, as the shell's colour is ([meshes.md](meshes.md)). A picture that comes before the last was painted replaces it. The caller decides the rate: a frame for every change of its screen, a few a second at most, is plenty for a picture this size.

### Tests

- Fast tier: only a Pepper has a screen; the newest picture painted once, scaled, row 0 at the top; the display on the placeholder's tablet, the picture what the render shows there; the display following a tablet drawn tilted and further out; the op: a picture painted in sim mode and in mirror mode, a bad payload refused, no screen answered `shown: false`; the client sending it in mirror mode too.
- With Aldebaran's meshes (not in CI: their license): the display laid on the mesh's tablet, its bezel around it, checked by eye in a render (Dec 9, 2026).

## Open questions

None.
