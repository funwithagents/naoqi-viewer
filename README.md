# naoqi-viewer

naoqi-viewer shows a NAO or a Pepper live in a 3D window on your computer. Point it at any NAOqi (a real robot on your network, a [naoqi-sim](https://github.com/funwithagents/naoqi-sim) robot, a desktop `naoqi-bin`) and the window moves as the robot does, with what its cameras see and the people it perceives.

It only watches: it reads the joint angles from NAOqi 50 times a second and never writes to the robot, so nothing needs installing or changing on the robot side. It is a **kinematic mirror, not a physics simulation**. naoqi-sim also uses it as the robot's simulated world, where it renders the scene the robot's cameras see.

> [!IMPORTANT]
> **Unofficial.** naoqi-viewer is an independent project. It is not affiliated with or endorsed by Aldebaran or Maxtronics; NAO, Pepper and NAOqi are their trademarks. naoqi-viewer contains none of their software or meshes: its robot models are converted from the open NAO and Pepper URDFs and drawn with simple shapes of our own, and Aldebaran's meshes are downloaded to your machine only after you accept their license.

## Quick start

You need [uv](https://docs.astral.sh/uv/) on macOS (Apple silicon), Linux x86_64 or Windows x64 ([requirements](#requirements)). Then:

```bash
# 1. Install naoqi-viewer
uv tool install --python 3.12 "naoqi-viewer @ git+https://github.com/funwithagents/naoqi-viewer"

# 2. Optional: Aldebaran's NAO and Pepper meshes (explains, then shows a license: type "yes" to each)
naoqi-viewer fetch-meshes

# 3. Watch the robot on this computer (naoqi-sim, or a desktop naoqi-bin)
naoqi-viewer view
```

The terminal says it is waiting for NAOqi; once the robot answers, the window opens on it. Close the window, or `Ctrl-C` in the terminal, to stop.

To watch a **real robot**, give its address in a config file (every other setting keeps its default):

```bash
echo '{ "naoqi": { "url": "tcp://192.168.1.42:9559" }, "cameras_display": true }' > my-robot.json
naoqi-viewer view --config my-robot.json
```

The window then shows the robot and, in its top-right corner, its two head cameras.

## Requirements

- **macOS 11+ on Apple silicon, Linux x86_64 (glibc 2.28+) or Windows x64.** The `qi` wheels exist for those only.
- **[uv](https://docs.astral.sh/uv/)**, which installs Python (3.12 or later) itself. `qi` (the NAOqi client library, 3.1.8 or later) comes from [funwithagents/libqi-python](https://github.com/funwithagents/libqi-python)'s package index, not PyPI, whose `qi` is an older 3.1.5; uv finds it on its own. With pip, add `--extra-index-url https://funwithagents.github.io/libqi-python/simple/`.
- **A display** for the window. On macOS the window needs `mjpython`, which comes with MuJoCo; naoqi-viewer starts it for you.
- **Headless rendering** (sim mode, no window): on Linux, Mesa's EGL (`apt install libegl1 libopengl0 libgl1-mesa-dri` on slim images); on Windows, OpenGL 2 or later from a GPU driver, or on a machine without one (a VM), Mesa's `opengl32.dll` and `libgallium_wgl.dll` ([mesa-dist-win](https://github.com/pal1000/mesa-dist-win), `x64/`) next to the Python the environment was made from.

## The window

- **The robot** the target runs (a NAO or a Pepper, as NAOqi names it), posed as it is now.
- **A status overlay** (`F9`): the target, its NAOqi version, the robot and its colour (`NAO V5 · RedP185C`), the update rate and how old the data is.
- **The head cameras** (`cameras_display`, `F10` to hide): the two cameras as NAOqi serves them, mirrored left to right like a car mirror since the view faces the robot (`F11` switches).
- **The people** NAOqi perceives (`people_display`): a marker for each.
- **A ghost** (`ghost`): a translucent copy of the commanded pose over the measured one, which shows limbs that are blocked or have stiffness off.
- **Touch**: a double-click on one of the robot's touch sensors (head, hands, feet bumpers, chest button) flashes it and reports a `TouchEvent` to the program that launched the viewer (naoqi-sim presses the sensor in its NAOqi). Anywhere else, a double-click keeps MuJoCo's meaning.

- **The camera** starts free, facing the robot: `F12` locks it on the robot so it follows it when it walks (panning off), and `F12` again (or `Esc`) frees it.

The rest of the mouse and keyboard is MuJoCo's viewer: drag to rotate, right-drag to pan, scroll to zoom.

## Commands

| Command | Does |
| --- | --- |
| `naoqi-viewer view [--config FILE]` | Opens a viewer and returns when its window closes. Without a config, it watches a NAOqi on `127.0.0.1:9559` in an empty scene. |
| `naoqi-viewer fetch-meshes [--robot nao\|pepper] [--remove]` | Explains what it installs, shows the license and waits for you to type `yes` to each, then installs Aldebaran's meshes. `--remove` deletes them. |
| `naoqi-viewer check-model URL` | Moves a NAOqi through random poses and checks the model against NAOqi's own kinematics (2 mm, 1°). **It moves every joint**, so it refuses a real robot unless you add `--allow-real`. |

`-v` / `-q` before the command set the log level; `--help` after it lists every option. Exit codes: 0 for success, 1 for a failure, 2 for a usage or config error.

## The config file

Everything `view` does is set by one JSON file. Every key is optional; these are the defaults:

```json
{
  "mode": "mirror",
  "headless": false,
  "naoqi": { "url": "tcp://127.0.0.1:9559", "rate_hz": 50 },
  "world": { "scene": "empty", "variant": "auto", "robot": "auto" },
  "ghost": false,
  "cameras_display": false,
  "cameras_mirror": true,
  "people_display": false,
  "launch_timeout_s": 30,
  "robot_timeout_s": null
}
```

| Key | What it does |
| --- | --- |
| `mode` | `mirror` watches a robot, usually a real one. `sim` is the simulated world of naoqi-sim: it can also render the head cameras on request and run headless. |
| `headless` | No window, offscreen rendering only. `sim` mode only, and not with `ghost`, `cameras_display` or `people_display`, which are drawn in the window. |
| `naoqi.url` | The robot: `tcp://host:port`, `host:port`, or a bare host (port 9559). |
| `naoqi.rate_hz` | How often the pose is read. |
| `world.scene` | `empty`, `table` (something for the cameras to see), or a path to your own MuJoCo scene ending in `.xml`, relative to the config file. |
| `world.variant` | `auto` draws Aldebaran's meshes when installed and the placeholder shapes otherwise; `placeholder` or `aldebaran` force one. |
| `world.robot` | `auto` draws the robot NAOqi names, so the window waits for NAOqi; `nao` or `pepper` draws that one and opens at once. |
| `ghost`, `cameras_display`, `cameras_mirror`, `people_display` | The window's layers, [above](#the-window). The camera display costs NAOqi one camera subscription (QVGA, 10 fps), removed when the viewer closes. |
| `launch_timeout_s` | How long to wait for the window to open, once the robot is known. |
| `robot_timeout_s` | How long to wait for NAOqi to name its robot; `null` waits as long as it takes (a robot being switched on). |

An unknown key or a bad value fails at load time and names the key, for example `naoqi.rate_hz must be a positive, finite number, got 0`. [examples/configs/](examples/configs/) has ready-made files: `mirror.json` (a real robot), `sim-table.json` and `sim-headless.json` (naoqi-sim's world, with and without a window).

## Use it from Python

Add naoqi-viewer to a project on Python 3.12 or later:

```bash
uv add "naoqi-viewer @ git+https://github.com/funwithagents/naoqi-viewer"
```

```python
from naoqi_viewer import NaoqiViewer, NaoqiViewerConfig

config = NaoqiViewerConfig.from_dict({"mode": "sim", "world": {"scene": "table"}})
with NaoqiViewer(config) as viewer:  # opens the viewer, closes it on the way out
    frame = viewer.camera_frame("top", 640, 480)  # frame.image: (480, 640, 3) uint8 RGB
    print(viewer.status())  # target, NAOqi version, rate, data age…
    viewer.wait()  # until the window is closed
```

- Each viewer runs in **its own process**: importing `naoqi_viewer` loads neither MuJoCo nor `qi`, and the viewer process exits when yours does.
- Entering the `with` block (or `launch()`) returns once the window is up, and the viewer keeps reconnecting to NAOqi in the background. If the viewer cannot start (a missing scene, meshes asked for but not installed, no display), it raises `LaunchError`.
- In `sim` mode, `viewer.props` puts faces and objects in the scene, for the robot's cameras to see.
- `NaoqiViewer(config, on_event=...)` receives the window's `TouchEvent`s.
- A config is plain JSON with no top-level key of its own, so a program can embed it as one block of its own config and build it with `NaoqiViewerConfig.from_dict(block)`.
- Errors: `ConfigError`, `LaunchError`, `ViewerClosed`, and `ModeError` (`camera_frame` in mirror mode).

The design behind it is in [specs/api.md](specs/api.md).

## Aldebaran's meshes

Without them, the robot is drawn with simple placeholder shapes of our own, and everything else works the same. Aldebaran's NAO and Pepper meshes are under **CC BY-NC-ND 4.0 (non-commercial)**, and are never part of this repository or its package. `naoqi-viewer fetch-meshes` downloads a pinned, encrypted archive from [funwithagents/naoqi-meshes](https://github.com/funwithagents/naoqi-meshes) and unlocks it only after you have typed `yes`. They go into your user data directory, once for every project on the machine (naoqi-sim's `fetch-meshes` installs the same ones); the model built from them exists only in memory, and the window credits Aldebaran whenever they are on screen.

With the meshes, the robot's coloured parts take the colour it reports (`RobotConfig/Body/Color`), or its version's usual one: orange for a NAO V4, blue for a V5, dark grey for a V6.

## Compatibility

| NAOqi | Robot | State |
| --- | --- | --- |
| 2.1.4.13 | NAO V5 | Validated: the model matches NAOqi's kinematics within 0.03 mm and 0.03°, and CI runs against naoqi-sim's NAOqi 2.1 |
| 2.5.10.7 | Pepper | The model matches naoqi-sim's NAOqi 2.5 (0.00 mm, 0.06°); not yet checked on a real Pepper, nor in CI |
| 2.8 | NAO V6 | Should work through the same calls; not validated yet |

naoqi-viewer is one of three packages around NAOqi: [naoqi-bridge](https://github.com/funwithagents/naoqi-bridge), [naoqi-sim](https://github.com/funwithagents/naoqi-sim) (which installs naoqi-viewer with its `viewer` extra) and this one.

## Development

```sh
git clone https://github.com/funwithagents/naoqi-viewer.git
cd naoqi-viewer
uv sync --dev
uv run ruff check . && uv run ruff format .
uv run pyright
uv run pytest                                          # fast tier: in-process mock NAOqi, no network
NAOQI_URL=tcp://127.0.0.1:9559 uv run pytest tests-e2e # live tier against a running NAOqi
```

The project is spec-driven: start with [specs/_overview.md](specs/_overview.md) for the architecture and status, and read [AGENTS.md](AGENTS.md) for the workflow. Issues and pull requests: [CONTRIBUTING.md](CONTRIBUTING.md).

## License

naoqi-viewer's own code, its robot models and its scenes are Apache-2.0: see [LICENSE](LICENSE) and [NOTICE](NOTICE). What they come from, or what it downloads, keeps its own license:

- **The NAO model** is derived from the [ros-naoqi](https://github.com/ros-naoqi/nao_robot) NAO URDF, BSD-3-Clause; **the Pepper model** from the [ros-naoqi](https://github.com/ros-naoqi/pepper_robot) Pepper URDF, Apache-2.0. Both are vendored in `third_party/`, with [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
- **Aldebaran's NAO and Pepper meshes** are CC BY-NC-ND 4.0, non-commercial, and installed only after you accept that license.
