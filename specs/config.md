---
code:
  - src/naoqi_viewer/config.py
  - examples/configs/mirror.json
  - examples/configs/sim-table.json
  - examples/configs/sim-headless.json
tests:
  - tests/test_config.py
---

# Configuration

**Status:** Implemented

## Purpose

One declarative description of a viewer: which NAOqi to watch, in which mode, in which world, with which options. A `NaoqiViewer` ([api.md](api.md)) is built from it, the viewer process receives it, and `naoqi-viewer view --config` reads it from a file ([cli.md](cli.md)). A setup becomes reproducible and shareable as one JSON file, and a program embedding naoqi-viewer (naoqi-sim) can carry a viewer config as one block of its own config.

It follows the configuration pattern of naoqi-bridge (`NaoqiBridgeConfig`): frozen dataclasses, the same three loaders, defaults declared once, unknown keys rejected, errors naming the key path. naoqi-viewer can't import naoqi-bridge (the dependency chain stays one-way), so `config.py` carries its own small copy of the pattern.

## Decided

### `NaoqiViewerConfig` — structure

```json
{
  "mode": "sim",
  "headless": false,
  "naoqi": { "url": "tcp://127.0.0.1:9559", "rate_hz": 50 },
  "world": { "scene": "table", "variant": "auto", "robot": "auto" },
  "ghost": false,
  "cameras_display": false,
  "cameras_mirror": true,
  "people_display": false,
  "launch_timeout_s": 30,
  "robot_timeout_s": null
}
```

```python
@dataclass(frozen=True)
class NaoqiViewerConfig:
    mode: Mode = "mirror"                        # "mirror" | "sim" (api.md, two modes)
    headless: bool = False                       # no window, offscreen rendering only (api.md, Headless)
    naoqi: NaoqiSettings = field(default_factory=NaoqiSettings)
    world: WorldSettings = field(default_factory=WorldSettings)
    ghost: bool = False                          # draw the commanded pose (viewer.md, Ghost)
    cameras_display: bool = False                # show the head cameras from ALVideoDevice (cameras.md)
    cameras_mirror: bool = True                  # draw those pictures mirrored, F11 to switch (cameras.md)
    people_display: bool = False                 # draw NAOqi's people from ALMemory as markers (people.md)
    launch_timeout_s: float = 30.0               # how long launch() waits for the window, once the robot is known
    robot_timeout_s: float | None = None         # how long launch() waits for NAOqi to name its robot; None: no limit

@dataclass(frozen=True)
class NaoqiSettings:
    url: str = "tcp://127.0.0.1:9559"            # tcp://host:port, host:port, or a bare host (port 9559)
    rate_hz: float = 50.0                        # pose polling rate (source.md)

@dataclass(frozen=True)
class WorldSettings:
    scene: str = "empty"                         # a bundled scene name, or a path to an MJCF file
    variant: Variant = "auto"                    # "auto" | "placeholder" | "aldebaran" (model.md)
    robot: RobotChoice = "auto"                  # "auto" | "nao" | "pepper": which robot to draw (api.md, Which robot)
```

- `mode` sits at the top level: it decides what the viewer is for (and which requests it accepts), not a detail of one block. `headless` sits next to it for the same reason: it decides whether the viewer has a window at all ([api.md](api.md), Headless).
- Every block and field is optional. Missing ones take the defaults above. **A default is declared once**, on the dataclass field; the loaders read only the keys present and let the dataclass apply the rest, so a default can't drift between code and JSON.
- **The default URL is the local machine** (`tcp://127.0.0.1:9559`: a local naoqi-sim or `naoqi-bin`). `NaoqiViewerConfig()` is therefore valid: a viewer built from it waits for a NAOqi to appear, then opens on the robot it runs ([api.md](api.md), "Which robot").
- **`world.robot`** is which robot the window draws. `"auto"`, the default, draws the robot NAOqi names in `RobotConfig/Body/Type`, so the viewer waits for NAOqi before it opens. `"nao"` or `"pepper"` draws that robot whatever NAOqi says, and opens at once, reconnecting in the background as before: for a target that names no robot (a desktop `naoqi-bin` running a Pepper) or a window wanted before NAOqi is up.
- **`robot_timeout_s`** bounds that wait (`null`, the default: wait as long as it takes, which suits `naoqi-viewer view` on a robot being switched on). It only applies with `world.robot` `"auto"`. `launch_timeout_s` keeps its meaning, the time for the window to open, counted from when the robot is known.

### Loaders and validation

- Every config class has the same three constructors: `from_dict(data)`, `from_json(text)` (parses, then `from_dict`), and `from_json_file(path)` (reads, then `from_json`; an error about the file names its path). All share one validation path.
- `to_dict()` returns the full config, every field included, as JSON-compatible data. `from_dict(config.to_dict()) == config`. It is how a `NaoqiViewer` hands its config to the viewer process ([api.md](api.md)).
- Errors raise `ConfigError(ValueError)`, whose message names the offending key path (e.g. `naoqi.rate_hz must be a positive, finite number, got 0`). It carries `key` (the path, empty when the error isn't about one key) and `detail`.
- **Unknown keys are errors**, so a typo fails when the config loads.
- **Type and range checks:** `mode` ∈ `{"mirror", "sim"}`; `naoqi.url` a non-empty string; `naoqi.rate_hz` and `launch_timeout_s` positive, finite numbers; `robot_timeout_s` `null` or a positive, finite number; `world.scene` a non-empty string; `world.variant` ∈ `{"auto", "placeholder", "aldebaran"}`; `world.robot` ∈ `{"auto", "nao", "pepper"}`; `ghost`, `cameras_display`, `cameras_mirror`, `people_display` and `headless` booleans. Booleans are not accepted as numbers.
- **Headless combinations:** `headless: true` requires `mode: "sim"`. A headless mirror would have nothing to show, since mirror mode serves no camera frames, so it is a `ConfigError` on `headless`. `headless: true` with `ghost: true` is a `ConfigError` on `ghost`, because the ghost is drawn only in the window, never in camera frames. `headless: true` with `cameras_display: true` is a `ConfigError` on `cameras_display` for the same reason: the pictures are drawn in the window ([cameras.md](cameras.md)). `cameras_display` is valid in both modes: the pictures come from NAOqi's `ALVideoDevice`, which a real robot and naoqi-sim both serve. `cameras_mirror` only matters with the display on, so it is accepted with `headless` and in both modes, and does nothing there. `headless: true` with `people_display: true` is a `ConfigError` on `people_display`, for the same reason as the camera pictures: the markers are drawn in the window ([people.md](people.md)); `people_display` is valid in both modes, since a real robot and a client on naoqi-sim both publish the keys it reads.
- Whether the machine can render offscreen (an OpenGL backend for headless mode) is checked when the viewer starts, not at load, like the meshes below.
- **Scenes:** a `scene` ending in `.xml` is a path, anything else a bundled scene name (as `load_world` reads it, [model.md](model.md)). An unknown bundled name is a `ConfigError` when the config loads, listing the bundled scenes. A path is checked when the viewer starts, not at load (the file may be written later); a relative path read by `from_json_file` is resolved against the config file's directory, so a config and its scene can travel together.
- Whether Aldebaran's meshes are installed (`variant: "aldebaran"`) is checked when the viewer starts, not at load: it's a property of the machine, not of the file.
- `config.py` imports neither `mujoco` nor `qi`, so building a config costs a caller nothing (the same rule as `client.py`).

### Embedding

The whole `NaoqiViewerConfig` is one JSON object with no top-level key of its own, so another program's config can hold it as a block (for example naoqi-sim's `"viewer": { … }`) and build it with `NaoqiViewerConfig.from_dict(block)`. A `ConfigError` raised there names keys relative to the block; the embedding program prefixes its own path, as naoqi-bridge's server configs do with their `bridge` block.

### Example files

`examples/configs/` holds ready-to-use files kept in sync with this spec:

- `mirror.json`: mirror mode on a robot (its URL to fill in), ghost and camera display on;
- `sim-table.json`: sim mode on a local NAOqi, the `table` scene, camera display on;
- `sim-headless.json`: the same, headless (so without the camera display), as a CI job would run it.

## Open questions

1. **Shared config helpers**: naoqi-bridge and naoqi-viewer each carry the same small config pattern. If a third package needs it, extracting it into a shared package (that all three may depend on) is cheaper than a third copy. Deferred until then.
