"""Pose sources: where the robot's pose comes from, read from NAOqi over qi."""

import logging
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Literal, Protocol

import qi

from naoqi_viewer.config import Robot
from naoqi_viewer.model import NaoPose, robot_for_type

_log = logging.getLogger(__name__)

_DEFAULT_PORT = 9559
_CANCEL_POLL = 0.05  # s between checks of `cancel` during one connect attempt
_RECONNECT_FIRST_DELAY = 0.5  # s, doubling up to _RECONNECT_MAX_DELAY
_RECONNECT_MAX_DELAY = 5.0
_FRAME_WORLD = 1

Target = Literal["real", "naoqi-sim", "virtual"]


@dataclass(frozen=True)
class Sample:
    seq: int  # increments with each new sample, starting at 1
    pose: NaoPose  # measured pose
    commanded: NaoPose | None  # commanded angles (same torso), when requested
    received_at: float  # time.monotonic() when the sample arrived


# What a NAO publishes about itself, as its robot model lists it (naoqi-sim publishes them too).
_ROBOT_KEYS = (
    "RobotConfig/Body/Type",
    "RobotConfig/Body/Version",
    "RobotConfig/Body/Color",
    "RobotConfig/Head/Color",
)


@dataclass(frozen=True)
class TargetInfo:
    url: str
    target: Target
    naoqi_version: str | None
    robot_type: str | None = None  # RobotConfig/Body/Type: "Nao", "Juliette" (a Pepper)
    robot_version: str | None = None  # RobotConfig/Body/Version: "5.0.0", "1.1.0"
    robot_color: str | None = (
        None  # RobotConfig/Body/Color, else Head/Color: "RedP185C"
    )

    @property
    def robot_kind(self) -> Robot | None:
        """The robot its type names ("nao", "pepper"), or None when it names none we draw."""
        return robot_for_type(self.robot_type)

    @property
    def robot(self) -> str | None:
        """The robot for people: "NAO V5", "Pepper (body 1.1.0)"; None when neither its type nor
        its version is known."""
        kind = self.robot_kind
        if kind == "pepper":
            # A Pepper's body version (1.1.0) isn't the one people call it by (1.8): shown as is.
            body = f" (body {self.robot_version})" if self.robot_version else ""
            return f"Pepper{body}"
        parts: list[str] = []
        if self.robot_type is not None:
            parts.append("NAO" if kind == "nao" else self.robot_type)
        if self.robot_version is not None:
            parts.append(_version_label(self.robot_version))
        return " ".join(parts) or None


def _version_label(version: str) -> str:
    """ "5.0.0" -> "V5", "3.3.0" -> "V3.3"; anything not of that shape as given."""
    numbers = version.split(".")
    if len(numbers) < 2 or not all(n.isdigit() for n in numbers):
        return version
    major, minor = int(numbers[0]), int(numbers[1])
    return f"V{major}" if minor == 0 else f"V{major}.{minor}"


class PoseSource(Protocol):
    @property
    def info(self) -> TargetInfo | None: ...  # None until the first connection

    def latest(self) -> Sample | None: ...  # never blocks; None before the first sample

    def rate(self) -> float: ...  # samples per second over the last second

    def close(self) -> None: ...


def normalize_url(url: str) -> str:
    """`tcp://host:port` as given; a bare `host` (or `host:port`) gets `tcp://` and port 9559."""
    if "://" in url:
        return url
    return f"tcp://{url}" if ":" in url else f"tcp://{url}:{_DEFAULT_PORT}"


def _wait_connected(session: Any, url: str, cancel: threading.Event | None) -> None:
    """Connect `session`, raising RuntimeError on failure. One TCP attempt can take seconds (a
    refused port on Windows, an unreachable host anywhere), so a set `cancel` gives it up."""
    future = session.connect(url, _async=True)
    if cancel is not None:
        while not future.isFinished():
            if cancel.wait(_CANCEL_POLL):
                future.cancel()
                session.close(_async=True)  # don't wait out the pending attempt
                raise ConnectionError(f"connecting to NAOqi at {url} was cancelled")
    future.value()


def connect(url: str, *, cancel: threading.Event | None = None) -> Any:
    """Open a qi session to NAOqi, in one attempt (libqi 3.1.8 fixed the 3.1.6 wheels' failed
    connects, which needed retries).

    Returns the connected qi.Session. Raises ConnectionError if NAOqi can't be reached, or as
    soon as `cancel` is set, even during the attempt.
    """
    url = normalize_url(url)
    if cancel is not None and cancel.is_set():
        raise ConnectionError(f"connecting to NAOqi at {url} was cancelled")
    session = qi.Session()
    try:
        _wait_connected(session, url, cancel)
    except RuntimeError as exc:
        session.close()
        raise ConnectionError(f"could not connect to NAOqi at {url}: {exc}") from None
    return session


def identify(session: Any, url: str) -> TargetInfo:
    services = {service["name"] for service in session.services()}
    if "NaoqiSim" in services:
        target: Target = "naoqi-sim"
        version = str(session.service("ALMemory").getData("NaoqiSim/NaoqiVersion"))
    elif "ALSystem" in services:
        target, version = "real", str(session.service("ALSystem").systemVersion())
    else:
        # A plain desktop naoqi-bin has neither service, and no way to ask its version.
        target, version = "virtual", None
    robot_type, robot_version, body_color, head_color = _robot_keys(session)
    # A Pepper's model file names no colour: both keys hold 0.
    body_color, head_color = (None if c == "0" else c for c in (body_color, head_color))
    return TargetInfo(
        url,
        target,
        version,
        robot_type=robot_type,
        robot_version=robot_version,
        robot_color=body_color if body_color is not None else head_color,
    )


def _robot_keys(session: Any) -> list[str | None]:
    """The `RobotConfig/` keys, each a stripped string or None (missing, empty). A target that
    can't answer has none: the robot only labels the window and colours the meshes."""
    try:
        values = session.service("ALMemory").getListData(list(_ROBOT_KEYS))
    except RuntimeError as exc:
        _log.info("could not read which robot it is: %s", exc)
        return [None] * len(_ROBOT_KEYS)
    texts = [None if v is None else str(v).strip() or None for v in values]
    if len(texts) != len(_ROBOT_KEYS):
        return [None] * len(_ROBOT_KEYS)
    return texts


def wait_for_target(
    url: str, *, timeout: float | None = None, cancel: threading.Event | None = None
) -> TargetInfo:
    """Wait until NAOqi at `url` answers, and identify it (the viewer then knows which robot to
    draw). Retries with NaoqiSource's backoff and says so in the log: a warning, then one INFO
    line per retry. Raises TimeoutError past `timeout` (s; None: no limit), ConnectionError as
    soon as `cancel` is set."""
    url = normalize_url(url)
    deadline = None if timeout is None else time.monotonic() + timeout
    delay = _RECONNECT_FIRST_DELAY
    attempt = 0
    while True:
        try:
            session = connect(url, cancel=cancel)
        except ConnectionError as exc:
            if cancel is not None and cancel.is_set():
                raise
            error = str(exc).removeprefix(f"could not connect to NAOqi at {url}: ")
        else:
            try:
                return identify(session, url)
            except (RuntimeError, ValueError, IndexError, TypeError) as exc:
                error = f"it answered, but could not be identified: {exc}"
            finally:
                session.close()
        attempt += 1
        # Said before any timeout: one attempt can outlast a short one (2 s refused on Windows).
        if attempt == 1:
            _log.warning(
                "no NAOqi at %s: %s; waiting for it, retrying every %g s at most",
                url,
                error,
                _RECONNECT_MAX_DELAY,
            )
        else:
            _log.info(
                "still waiting for NAOqi at %s: %s; retrying in %.1f s",
                url,
                error,
                delay,
            )
        if deadline is not None and time.monotonic() + delay > deadline:
            raise TimeoutError(
                f"no NAOqi at {url} within {timeout:g} s (last error: {error})"
            )
        if cancel is not None:
            if cancel.wait(delay):
                raise ConnectionError(f"waiting for NAOqi at {url} was cancelled")
        else:
            time.sleep(delay)
        delay = min(delay * 2, _RECONNECT_MAX_DELAY)


class NaoqiSource:
    """Polls a NAOqi's measured pose (and optionally the commanded one) on its own thread.

    Never blocks: connecting happens on the thread too. On any error it keeps the last sample and
    reconnects with backoff until `close()`. It never changes the robot's state.
    """

    def __init__(self, url: str, rate_hz: float = 50, commanded: bool = False) -> None:
        self._url = normalize_url(url)
        self._period = 1.0 / rate_hz
        self._commanded = commanded
        self._stop = threading.Event()
        self._info: TargetInfo | None = None
        self._latest: Sample | None = None
        self._seq = 0
        self._received: deque[float] = deque()
        self._received_lock = threading.Lock()
        self._thread = threading.Thread(
            target=self._run, name=f"NaoqiSource {self._url}", daemon=True
        )
        self._thread.start()

    @property
    def info(self) -> TargetInfo | None:
        return self._info

    def latest(self) -> Sample | None:
        return self._latest

    def rate(self) -> float:
        now = time.monotonic()
        with self._received_lock:
            while self._received and self._received[0] < now - 1.0:
                self._received.popleft()
            return float(len(self._received))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()

    def _run(self) -> None:
        delay = _RECONNECT_FIRST_DELAY
        while not self._stop.is_set():
            session = None
            try:
                session = connect(self._url, cancel=self._stop)
                self._info = identify(session, self._url)
                _log.info(
                    "connected to %s (%s, NAOqi %s, %s)",
                    self._url,
                    self._info.target,
                    self._info.naoqi_version,
                    self._info.robot or "unknown robot",
                )
                delay = _RECONNECT_FIRST_DELAY
                self._poll(session)
            # qi raises RuntimeError; a malformed NAOqi reply surfaces as ValueError/IndexError/TypeError.
            except (
                RuntimeError,
                ConnectionError,
                ValueError,
                IndexError,
                TypeError,
            ) as exc:
                if self._stop.is_set():
                    break
                _log.warning(
                    "NAOqi at %s: %s; retrying in %.1f s", self._url, exc, delay
                )
            finally:
                if session is not None:
                    session.close()
            if self._stop.wait(delay):
                break
            delay = min(delay * 2, _RECONNECT_MAX_DELAY)

    def _poll(self, session: Any) -> None:
        """Poll until close() (returns) or a qi error (raises)."""
        motion = session.service("ALMotion")
        # Every name goes into the poses: PoseWriter ignores (and logs once) those its model
        # doesn't know, so one source serves either robot.
        names = list(motion.getBodyNames("Body"))

        due = time.monotonic()
        while not self._stop.is_set():
            measured = motion.getAngles("Body", True)
            torso = motion.getTransform("Torso", _FRAME_WORLD, True)
            pose = NaoPose.from_naoqi(names, measured, torso)
            commanded = None
            if self._commanded:
                angles = motion.getAngles("Body", False)
                commanded = NaoPose.from_naoqi(names, angles, torso)
            self._publish(pose, commanded)
            # Ticks are due on a fixed schedule, so sleep overshoot doesn't lower the rate. After an
            # overrun the next tick starts at once and the schedule restarts from now: no catching up.
            due += self._period
            remaining = due - time.monotonic()
            if remaining <= 0:
                due = time.monotonic()
            elif self._stop.wait(remaining):
                return

    def _publish(self, pose: NaoPose, commanded: NaoPose | None) -> None:
        now = time.monotonic()
        self._seq += 1
        self._latest = Sample(self._seq, pose, commanded, now)
        with self._received_lock:
            self._received.append(now)
