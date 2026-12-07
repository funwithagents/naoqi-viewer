# naoqi-viewer

naoqi-viewer is the MuJoCo window for NAO and Pepper, one of the three packages of the NAO toolkit (naoqi-bridge, naoqi-sim, naoqi-viewer). Its core idea is a kinematic mirror, not a physics simulation: it reads joint angles and the torso pose from any NAOqi endpoint over qi, writes them into the model's `qpos`, runs `mj_kinematics` and renders. It is a Python library: a `NaoqiViewer`, built from a JSON-friendly `NaoqiViewerConfig`, starts the viewer in its own process with `launch()` (where MuJoCo's window and `mjpython` live) and controls it. The same viewer watches a real robot, or acts as naoqi-sim's simulated world, where naoqi-sim passes a scene, puts props in it (faces, objects) and pulls head-camera frames to inject into `ALVideoDevice`. In both, the window can show the two head cameras as NAOqi serves them, read back from `ALVideoDevice`, and the people NAOqi knows about as markers. naoqi-viewer also owns the NAO model: one MJCF, converted once from the BSD-3 URDF and committed, ships in the package with styled placeholder visuals of our own. Aldebaran's meshes replace those visuals only on the user's machine, after a license-gated `fetch-meshes`, because they must never enter the repository or a package. naoqi-viewer depends on libqi alone, never on naoqi-bridge or naoqi-sim, so the dependency chain stays one-way.

The big picture (goals, scope, architecture, status, licensing) is in [_overview.md](_overview.md).

## Specs

<!-- One row per concept spec. Keep the Status column in sync with each spec's `**Status:**` line. -->

| Spec | Description | Status |
|---|---|---|
| [project.md](project.md) | Project structure and tooling: Python version, packaging with uv, `qi` from the libqi fork's package index, platforms (macOS arm64, Linux x86_64, Windows x64), layout conventions | Implemented |
| [testing.md](testing.md) | Testing strategy: two-tier `tests/`/`tests-e2e/` split, in-process mock NAOqi (with an `ALVideoDevice`, a NAO's or a Pepper's body), a real headless viewer in the fast tier, live tier gated on `NAOQI_URL` and headless unless `NAOQI_VIEWER_E2E_WINDOW`; the platform skips | Implemented |
| [model.md](model.md) | The NAO and Pepper MJCF models: committed `nao.xml` and `pepper.xml` from their URDFs, the robot read from `RobotConfig/Body/Type`, joints, couplings, sensors, cameras, effector sites, placeholder visuals, touch zones named after NAOqi's touch keys and `touch_zone_at` (the zone a clicked point lands on); scenes, with the props pool appended in sim mode; `NaoPose` and `PoseWriter` | Implemented |
| [meshes.md](meshes.md) | `fetch-meshes [--robot]`: two license steps, then naoqi-meshes' encrypted OBJ/PNG archive of each robot (one release, `r2` with the Pepper's) unlocked locally, and its removal; and loading Aldebaran's meshes in place of the placeholder visuals, their coloured parts painted in the robot's colour | Implemented |
| [source.md](source.md) | Pose sources: `wait_for_target` before the window opens, `connect()` in one attempt that `cancel` can give up, `NaoqiSource` polling NAOqi at 50 Hz with reconnect, target identification and the robot (`RobotConfig/` keys) | Implemented |
| [viewer.md](viewer.md) | The render loop on `mujoco.viewer.launch_passive`: pose → `mj_kinematics` at 60 Hz, status overlay, ghost, camera pictures, people markers, a double-click on a touch zone as a touch (with its flash), attribution; the windowless headless loop | Implemented |
| [cameras.md](cameras.md) | Camera display: `CameraSource` reading both head cameras from `ALVideoDevice` (one subscription, QVGA, YUV422 converted to RGB on the host, 10 fps, reconnect, no leaked subscriptions) in both modes, and the two pictures in the window's top-right corner, mirrored by default, with their age in the status overlay; `cameras_display`, off by default | Implemented |
| [props.md](props.md) | Props: a pool of hidden mocap bodies appended to every sim-mode scene (4 portrait faces, 8 primitive objects), spawned, placed (at once or over a duration), despawned and cleared through `viewer.props` at a pose in the scene's frame (position and rotation, identity by default: a face shows its picture toward -x), geometry only; protocol 2 ops; public-domain portraits bundled | Implemented |
| [people.md](people.md) | People display: `PeopleSource` subscribing to `ALPeoplePerception` at 200 ms while it runs and reading NAOqi's `PeoplePerception/` keys from ALMemory (10 Hz, both modes), drawn as labelled spheres in the window's user scene at each person's world position, never in a camera render; on with the `people_display` flag alone, off by default | Implemented |
| [config.md](config.md) | `NaoqiViewerConfig`: mode, headless, NAOqi, world (with `robot`), `robot_timeout_s`, ghost, cameras_display, cameras_mirror, people_display; `from_dict`/`from_json`/`from_json_file`, `to_dict`, `ConfigError` naming the key; example files | Implemented |
| [api.md](api.md) | Public API: `NaoqiViewer(config)` drawing the robot NAOqi names (the robot chosen before the window opens), with `launch()` starting the viewer in its own process (`mjpython` on macOS), `camera_frame`, `props`, `status`, `wait`, `close`; headless sim with offscreen rendering (Mesa's EGL on Linux, GLFW on Windows); UTF-8 pipes; loopback protocol 3, with the events the viewer pushes (`touch`) delivered to `on_event`; bundled scenes | Implemented |
| [check_model.md](check_model.md) | `check-model`: forward-kinematics cross-check against NAOqi, 2 mm / 1°, for the robot the target names (a NAO's five effectors, a Pepper's four) | Implemented |
| [ci.md](ci.md) | Continuous integration: `check`, `fast-tier`, `meshes` and `e2e-naoqi-sim` on GitHub's runners: the fast tier on Linux, macOS and Windows (Mesa's llvmpipe), the live tier headless and windowed against a real NAOqi 2.1 built by naoqi-sim at a pinned commit, its images cached | Implemented |
| [cli.md](cli.md) | Thin `naoqi-viewer` command: `view --config`, `check-model`, `fetch-meshes [--robot]` | Implemented |

Each spec also opens with a YAML **frontmatter** block declaring the `code:` and `tests:` files it governs — the spec → code/tests mapping the spec-drift checks use to scope what they compare. Keep it current when files move, and see [AGENTS.md](../AGENTS.md) ("Spec frontmatter") for the full convention.

### Status legend

- **Not started** — no design decisions made yet
- **Draft** — actively being brainstormed/defined, contains open questions
- **Stable** — design settled, reviewed and validated (open questions are deferrals only), **ready to implement but not necessarily implemented yet**. This is the design-review gate, before code is written.
- **Implemented** — a **Stable** spec that a `Done` plan has built: the code now exists and matches the spec (design and code in sync)
- **Updated** — an **Implemented** spec since edited in a way that needs new code, so the code no longer matches it; a new implementation plan is needed (or in progress) to catch up. Returns to **Implemented** once that plan is `Done`.
