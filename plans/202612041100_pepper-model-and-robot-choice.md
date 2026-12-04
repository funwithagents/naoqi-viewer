# Pepper model and the robot chosen before the window

**Status:** In progress

Implements `specs/model.md` ("The robots", "The Pepper"), `specs/source.md` (`wait_for_target`, a Pepper's keys and label), `specs/api.md` ("Which robot", the start order, `robot_model`), `specs/config.md` (`world.robot`, `robot_timeout_s`), `specs/viewer.md` (view distance, the mismatch line, the attribution per robot), `specs/check_model.md` (each robot's effectors) and `specs/testing.md` (the mock's Pepper body). It delivers a viewer that draws a Pepper when NAOqi runs one, with placeholder visuals; the Pepper's Aldebaran meshes and the two-step license are [202612041130](202612041130_meshes-per-robot-and-licence-steps.md). Depth and stereo cameras, and a Pepper in CI, are left out.

## Scope

- `third_party/pepper_description/` — `pepper.urdf`, `package.xml`, `SOURCE` (repository, commit, path); `THIRD_PARTY_NOTICES.md` — its notice
- `src/naoqi_viewer/models/pepper.xml` — the Pepper's model, converted once (a scratch script, not kept), then hand-maintained
- `src/naoqi_viewer/model.py` — `Robot`, `RobotModel`, `ROBOTS`, `robot_for_type`, `load_world(robot=)`, `resolve_variant(robot=)`, `TOUCH_ZONES` over both robots
- `src/naoqi_viewer/source.py` — `wait_for_target`, `TargetInfo.robot_kind`, the Pepper label, colour `0` as none, every body name kept in the poses
- `src/naoqi_viewer/config.py` — `world.robot`, `robot_timeout_s`
- `src/naoqi_viewer/protocol.py` — `ROBOT_PREFIX`
- `src/naoqi_viewer/client.py` — the two-phase wait, stdin pipe, stop on interrupt, `ViewerStatus.robot_model`
- `src/naoqi_viewer/viewer_process.py` — the robot chosen first (waiting with `wait_for_target`, cancelled when stdin closes), `NAOQI_VIEWER_ROBOT`, the world for that robot, `robot_model` in `status`
- `src/naoqi_viewer/viewer.py` — view distance and attribution per robot, the mismatch line
- `src/naoqi_viewer/check_model.py` — the robot from the target, its effectors, limited joints only
- `src/naoqi_viewer/cli.py` — `view`'s description; the waiting shows through logging
- `tests/mock_naoqi.py` — `body="pepper"`, `PEPPER_KEYS`, effectors from the robot's model
- `tests/test_model.py`, `tests/test_source.py`, `tests/test_config.py`, `tests/test_client.py`, `tests/test_viewer.py`, `tests/test_viewer_process.py`, `tests/test_check_model.py`, `tests/fake_viewer_process.py`, `tests/test_mock_naoqi.py` — the tests below
- `examples/configs/*.json` — `world.robot` and `robot_timeout_s` written out
- `AGENTS.md` — the project map's rows for `model.py` and `third_party/`

## Steps

1. Vendor the URDF and its `package.xml` from `ros-naoqi/pepper_robot` at the current `master` commit, with `SOURCE` and the notice.
2. Generate `pepper.xml` with a scratch script: bodies, joints (axes, URDF ranges, `HeadPitch` capped at NAOqi's 0.4451), inertials, finger equalities, cameras at the URDF frames with `fovy` 44.3, sites (`Head`, `LArm`, `RArm`, `Leg`, `imu`), collision primitives, actuators for the limited joints, `jointpos`, gyro and accelerometer; the placeholder visuals by hand; the 8 touch zones placed from their URDF frames onto the placeholder's surface (a ray along the frame's outward axis, then `meshes.fit_touch_zones` for the tilt), each with its drawn pad. Commit the output; from then on it is edited by hand.
3. `model.py`: the robot registry and `robot_for_type`; `load_world` and `resolve_variant` take `robot`; `PoseWriter` keeps working off the model (it already resolves names from it), with the follower test over the model's own body joints rather than `JOINT_NAMES`.
4. `source.py`: `wait_for_target` with the backoff and its log lines; `robot_kind`; the label; `0` colours as `None`; `_poll` keeps every body name.
5. `config.py`, `protocol.py`, `client.py`, `viewer_process.py`: the robot choice and the start order of `api.md`.
6. `viewer.py`: `ViewerState` takes the robot drawn; the camera distance; the mismatch line; the attribution text from the robot.
7. `check_model.py`: the robot's model and effectors, wheels left out.
8. Mock NAOqi with a Pepper body; tests for each step; examples and the project map.
9. Run `check-model` against naoqi-sim's Pepper (`naoqi-sim run --naoqi 2.5`), correct `pepper.xml` if it fails, record the result in `model.md`; open a windowed viewer on it, and the live tier's applicable tests.

## Verification

- `tests/test_model.py`: `pepper.xml` against its URDF (names, order, axes, ranges with the `HeadPitch` deviation, frames of cameras and sites); the touch zone tests over both robots; the head cameras of both robots see no head shell; `robot_for_type`.
- `tests/test_source.py`: a Pepper's keys give `robot_kind` `"pepper"` and `Pepper (body 1.1.0)`, colour `0` is `None`; `wait_for_target` returns once the mock serves, times out with `TimeoutError`, gives up on `cancel`, logs a warning then `INFO` lines.
- `tests/test_viewer_process.py` / `tests/test_client.py`: a headless viewer on a mock Pepper draws a Pepper (`status().robot_model`), on a mock without keys a NAO; `launch()` waits until the mock comes up; `robot_timeout_s` raises `LaunchError`; a named robot opens without NAOqi; the viewer process exits when its stdin closes while waiting.
- `tests/test_viewer.py`: the mismatch line, the view distance, the attribution per robot.
- `tests/test_check_model.py`: passes against a mock Pepper, fails with an effector error; the report names the robot.
- `uv run ruff check .`, `uv run ruff format --check .`, `uv run pyright`, `uv run pytest`; the live run of step 9. Then this plan and the specs it implements go `Done`/`Implemented` (the meshes' parts of `meshes.md`, `cli.md` and `ci.md` with the other plan).
