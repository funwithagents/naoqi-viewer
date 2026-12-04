---
code:
  - src/naoqi_viewer/source.py
tests:
  - tests/test_source.py
---

# Pose sources

**Status:** Implemented

## Purpose

Where the robot's pose comes from. The viewer asks a source for the latest sample on every frame and never waits on NAOqi. Everything qi-related on the pose's read side (connecting, reconnecting, polling, identifying the target) lives here, behind one small interface. The camera images are a second reader of the same shape, `CameraSource` in [cameras.md](cameras.md), which shares `connect()` and this spec's reconnection rules.

## Decided

### Interface

```python
@dataclass(frozen=True)
class Sample:
    seq: int                       # increments with each new sample, starting at 1
    pose: NaoPose                  # measured pose (model.md)
    commanded: NaoPose | None      # commanded angles (same torso), when requested
    received_at: float             # time.monotonic() when the sample arrived

@dataclass(frozen=True)
class TargetInfo:
    url: str
    target: Literal["real", "naoqi-sim", "virtual"]
    naoqi_version: str | None
    robot_type: str | None = None     # RobotConfig/Body/Type: "Nao", "Juliette" (a Pepper)
    robot_version: str | None = None  # RobotConfig/Body/Version: "4.0.0", "5.0.0", "6.0.0", "1.1.0"
    robot_color: str | None = None    # RobotConfig/Body/Color, else RobotConfig/Head/Color: "RedP185C"

    @property
    def robot(self) -> str | None: ... # "NAO V5", "Pepper (body 1.1.0)"; None when neither type nor version is known
    @property
    def robot_kind(self) -> Robot | None: ...  # model.robot_for_type(robot_type): "nao", "pepper" or None

class PoseSource(Protocol):
    info: TargetInfo | None                  # None until the first connection
    def latest(self) -> Sample | None        # never blocks; None before the first sample
    def rate(self) -> float                  # samples per second over the last second
    def close(self) -> None
```

- `latest()` is called by the render loop and never blocks. Sources produce samples on their own thread and swap in the newest one; older samples are dropped, never queued.
- Data age = `time.monotonic() - sample.received_at`, computed by the caller. Host receive time is used because NAOqi's `getAngles` carries no timestamp.

### `connect(url, *, cancel=None) -> qi.Session`

- Accepts `tcp://host:port`, `host:port`, or `host` alone (port 9559 implied); `normalize_url(url)` does that mapping.
- **One attempt**, then `ConnectionError` naming the URL and qi's error. The libqi 3.1.6 wheels failed some connects at once with `disconnected`, so `connect` used to retry 5 times with backoff; libqi 3.1.8, the floor ([project.md](project.md)), fixed it. Measured against naoqi-sim's NAOqi 2.1 with plain `session.connect` calls: 12 failures in 200 with 3.1.6, none in 200 with 3.1.8. Waiting for a NAOqi that isn't up yet, or one that went away, is `NaoqiSource`'s reconnection (below), not `connect`'s.
- `cancel` (a `threading.Event`) gives up the attempt with a `ConnectionError`, so `NaoqiSource.close()` doesn't wait out an attempt in flight: one TCP attempt can take seconds (a refused port takes about 2 s on Windows, measured on CI's `windows-2025` runner, where Linux and macOS refuse at once; an unreachable host or a port that never speaks qi takes longer). The attempt connects asynchronously (`session.connect(url, _async=True)`) and `connect` checks `cancel` every 50 ms while it is pending; once set, it cancels the attempt, closes the session without waiting and raises. A `cancel` already set when `connect` is called makes no attempt.
- Shared by `NaoqiSource`, [check_model.md](check_model.md) and the viewer process ([api.md](api.md)).

### `wait_for_target(url, *, timeout=None, cancel=None) -> TargetInfo`

Which robot to draw is known only once NAOqi answers, and a model can't be swapped under an open window, so the viewer process waits for its target before it loads the world ([api.md](api.md), "Which robot").

- Connects (`connect()`) and identifies the target (`identify`, below), then closes that session and returns the `TargetInfo`. The `NaoqiSource` the viewer then builds opens its own.
- While NAOqi can't be reached, it retries with `NaoqiSource`'s backoff (0.5 s doubling to a 5 s cap) and says so: the first failure is a warning, `no NAOqi at tcp://…: <qi's error>; waiting for it, retrying every 5 s at most`, each later one an `INFO` line `still waiting for NAOqi at tcp://…: <error>; retrying in <n> s`. These go to the viewer process's log, which reaches the caller's logging and the `naoqi-viewer view` terminal ([api.md](api.md)).
- `timeout` (s, `None` for no limit) bounds the whole wait: past it, `TimeoutError` naming the URL and the last error. A set `cancel` (a `threading.Event`) gives up at once, in flight too, with `ConnectionError`.

### `NaoqiSource(url, rate_hz=50, commanded=False)`

- **Never blocks**: the constructor only starts the source's thread, which connects (through `connect()`), then polls. An unreachable NAOqi is handled like a lost connection (see Robustness), so a viewer opens even when NAOqi isn't there yet ([api.md](api.md)).
- **On connect**:
  - reads `ALMotion.getBodyNames("Body")` once and keeps that order;
  - keeps every name in the samples' poses: which of them the model knows is `PoseWriter`'s business ([model.md](model.md)), which ignores the others and logs them once, so one source serves either robot;
  - identifies the target:
    - **`naoqi-sim`** if the `NaoqiSim` service exists, NAOqi version from the ALMemory key `NaoqiSim/NaoqiVersion` (not `NaoqiSim/Version`, which holds naoqi-sim's own version);
    - **`real`** if `ALSystem` exists, version from `ALSystem.systemVersion()`;
    - **`virtual`** otherwise: a plain desktop `naoqi-bin` has neither, and its version is unknown (`None`).
  - reads which robot it is, on every target, as a NAO publishes it (below).
- **The robot** (`robot_type`, `robot_version`, `robot_color`): one `ALMemory.getListData` of `RobotConfig/Body/Type`, `RobotConfig/Body/Version`, `RobotConfig/Body/Color` and `RobotConfig/Head/Color`, read with the target. NAOqi answers a missing key with `None` in its slot. A NAO's NAOqi publishes them from its robot model (read Dec 3, 2026 on a red NAO V5 under NAOqi 2.1.4.13: `Nao`, `5.0.0`, `RedP185C` for both colours), and naoqi-sim publishes them as a NAO does. A desktop `naoqi-bin` publishes none of them, so its fields stay `None`.
  - Each value is kept as a stripped string; an empty string, a key missing, or a colour of `0` is `None`. `robot_color` is the body's colour, else the head's (on a NAO both name the shell's colour, and the meshes paint one colour, [meshes.md](meshes.md)). A Pepper's model file gives both colour keys `0` (read on naoqi-sim's Pepper, Dec 4, 2026), which names no colour.
  - **A Pepper** publishes the same keys with its own values: `Juliette` as its type (Aldebaran's name for the Pepper's body, which `robot_for_type` reads as a Pepper, [model.md](model.md)) and its body's version, `1.1.0` on naoqi-sim's (a `JULIETTEY20B2C` model). That version is not the one people call a Pepper by (`1.8`), so the label does not turn it into one.
  - A `getListData` that fails (a target with no ALMemory) leaves the three `None`: it never fails the connection, since the robot only labels the window and colours the meshes.
  - `robot` labels it for people: for a NAO, `NAO` then the version as `V<major>`, with `.<minor>` when the minor isn't 0 (`5.0.0` → `V5`, `3.3.0` → `V3.3`; a version not of that shape is shown as given), joined by a space: `NAO V5`; for a Pepper, `Pepper`, then its body version in brackets as given, `Pepper (body 1.1.0)`; any other type as given, then the version as for a NAO. A type alone gives `NAO` or `Pepper`, a version alone `V5`.
- **Polling thread**: each tick calls `ALMotion.getAngles("Body", True)` and `ALMotion.getTransform("Torso", 1, True)` (frame 1 = world). With `commanded=True` it also calls `getAngles("Body", False)`. Ticks are due on a fixed schedule at `rate_hz` (timing each tick from its actual start would lose the sleep overshoot, about 3 ms per 20 ms on macOS, and run at ~43 Hz); if a tick overruns, the next one starts immediately and the schedule restarts from there, rather than catching up.
- **Robustness**: on a qi error, a disconnection or a failed `connect()`, the source keeps its last sample (the data age grows, which the viewer shows) and reconnects in the background with backoff (0.5 s doubling to a 5 s cap) until `close()`. After reconnecting it reads `getBodyNames` and the target again, because NAOqi may have restarted.
- **Read-only**: the source never calls anything that changes robot state.

## Open questions

1. **Polling cost**: two or three qi calls per tick at 50 Hz. If a real robot can't sustain the 30 Hz exit target, batching reads through `ALMemory.getListData` on the joint sensor keys is the fallback. It would need the per-version key maps that naoqi-bridge owns, so it's deferred until measured.
2. **Virtual-robot sensors**: whether `getAngles(..., True)` on a virtual robot returns commanded values (unconfirmed). It doesn't change this design; the ghost is simply identical to the robot there.
