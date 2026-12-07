# Touch by double-click

**Status:** In progress

Implements [viewer.md](../specs/viewer.md) ("Touch by double-click"), [model.md](../specs/model.md) ("Touch zones": `touch_zone_at`, `TOUCH_SENSORS`) and [api.md](../specs/api.md) ("Events", protocol 3). A double-click on a touch zone in the window becomes a `touch` event pushed to the caller, delivered to `on_event` as a `TouchEvent`; the zone flashes for 0.3 s. Holding a sensor from the window, and any other event (a pull on a body), are left out.

## Scope

- `src/naoqi_viewer/model.py` — `TOUCH_SENSORS`, `TOUCH_MARGIN`, `touch_zone_at`
- `src/naoqi_viewer/viewer.py` — `ViewerState.take_touch` and `draw_touch_flash`, `TOUCH_FLASH`, `TOUCH_FLASH_RGBA`; `run(..., on_touch=None)` reading `handle.perturb` under the lock
- `src/naoqi_viewer/protocol.py` — `PROTOCOL = 3`
- `src/naoqi_viewer/viewer_process.py` — `RequestServer.on_touch` writing the `touch` event; `main` passes it to `run`
- `src/naoqi_viewer/client.py` — `TouchEvent`, `ViewerEvent`; `NaoqiViewer(config, *, on_event=None)`; a reader thread routing answers and events, a dispatcher thread calling `on_event`; `close()` through the same reader
- `src/naoqi_viewer/__init__.py` — export `TouchEvent`, `ViewerEvent`
- `tests/test_model.py` — `touch_zone_at` on every zone of both robots, off zones, another body, a moved pose; a Pepper's bumper names
- `tests/test_viewer.py` — `take_touch` (a NAO's zones and a Pepper's) and the flash, offscreen
- `tests/test_client.py`, `tests/fake_viewer_process.py` — events pushed by the fake viewer process reach `on_event` in order, interleaved with answers; a raising callback; an unknown event; no callback
- `tests/test_viewer_process.py` — the server writes a `touch` event on the caller's connection between its answers; a Pepper's bumper as `ALTouch` names it
- `specs/viewer.md`, `specs/model.md`, `specs/api.md`, `specs/_index.md`, `specs/_overview.md` — statuses back to `Implemented` when done

## Steps

1. `model.py`: `TOUCH_SENSORS` from both robots' sensors (a Pepper's base bumpers named as `ALTouch` names them, `Bumper/<side>`); `touch_zone_at(model, data, body, point)`: the world point `xpos[body] + xmat[body] @ point`; for each zone geom of that body (cached per model: geom ids by body), the point in the geom's frame (`geom_xpos`, `geom_xmat`), divided by its half-extents plus `TOUCH_MARGIN` (box: the three sizes; ellipsoid: the three radii; cylinder: radius, radius, half-height); inside when the box's max norm (box), the Euclidean norm (ellipsoid), or the radial norm and the axial one (cylinder) are at most 1; the smallest norm wins.
2. `viewer.py`: `take_touch(perturb, now)`: `select <= 0` forgets the last selection and answers `None`; a selection equal to the last one (body and `localpos`) answers `None`; otherwise remember it, and when `touch_zone_at` names a zone, clear `perturb.select` (and `active`), forget the last selection, start the flash and answer the zone. `draw_touch_flash(scene, now)` appends the flashed zone's geom (its type, size, `geom_xpos`, `geom_xmat`, `TOUCH_FLASH_RGBA`) until `TOUCH_FLASH` has passed. In `run`: under the lock, `take_touch(handle.perturb, ...)` before the ghost, the flash after the people; `on_touch(zone)` after the lock.
3. `viewer_process.py`: `RequestServer.on_touch(zone)` sends `{"event": "touch", "sensor": TOUCH_SENSORS[zone], "zone": zone}` through `_send` (the loop's thread, as the answers); `main` passes `on_touch=server.on_touch` to `run`.
4. `protocol.py`: `PROTOCOL = 3`.
5. `client.py`: per run, a reader thread reads every message: with `event`, into the event queue; otherwise into the answer queue; at EOF or an error, a sentinel into both. `_request` writes under the lock and waits on the answer queue (the sentinel is `ViewerClosed`). A dispatcher thread drains the event queue into `on_event`, logging an exception at error level, an unknown event at debug. `close()` sends `stop`, waits up to `_STOP_TIMEOUT` for its answer through the queue, closes the connection, joins both threads (not from the dispatcher itself).
6. `__init__.py`: the exports.
7. Tests (Scope), then the statuses.

## Verification

`uv run ruff check .`, `uv run ruff format .`, `uv run pyright`, `uv run pytest`. The window's double-click checked by hand against naoqi-sim's 2.1 and 2.8 NAO and its 2.5 Pepper (`naoqi-sim run --naoqi <version> --viewer`): a double-click on the front head sensor flashes it and raises `FrontTactilTouched`; on the Pepper, a base bumper raises its `ALTouch` event. Then this plan `Done` and the three specs `Implemented`, here and in the indexes.
