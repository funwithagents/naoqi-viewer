"""The caller's side: a `NaoqiViewer`, built from a config, starts and drives a viewer process.

Standard library and numpy only: importing naoqi_viewer loads neither mujoco nor qi.
"""

import json
import logging
import os
import queue
import socket
import subprocess
import sys
import threading
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from types import TracebackType
from typing import IO, Any, Literal, Self

import numpy as np

from naoqi_viewer import protocol
from naoqi_viewer.config import NaoqiViewerConfig
from naoqi_viewer.props import (
    DEFAULT_OBJECT_COLOR,
    DEFAULT_OBJECT_SIZE,
    Kind,
    PropError,
    PropState,
    Shape,
)

_log = logging.getLogger(__name__)
_process_log = logging.getLogger("naoqi_viewer.viewer_process")
_LEVELS = {
    "DEBUG": logging.DEBUG,
    "INFO": logging.INFO,
    "WARNING": logging.WARNING,
    "ERROR": logging.ERROR,
    "CRITICAL": logging.CRITICAL,
}
_STDERR_TAIL_LINES = 50
_STOP_TIMEOUT = 5.0  # s for the viewer process to exit after `stop`
_KILL_TIMEOUT = 2.0
_WAIT_SLICE = 0.25  # s: an unbounded wait polls, so Ctrl-C reaches it on every platform
_JOIN_TIMEOUT = 2.0  # s for the connection's threads to end once it is closed

Camera = Literal["top", "bottom"]


class LaunchError(RuntimeError):
    """The viewer process couldn't start (the message includes the tail of its stderr)."""


class ViewerClosed(Exception):
    """The viewer has exited (window closed, `close()`, or a crash)."""


class ModeError(Exception):
    """The request isn't available in this viewer's mode."""


@dataclass(frozen=True)
class CameraFrame:
    image: np.ndarray  # (height, width, 3) uint8 RGB, row 0 = top of the image
    camera: str
    pose_seq: int  # Sample.seq the frame was rendered at (0: no pose yet)
    pose_age: float | None  # data age of that pose, s (None: no pose yet)


@dataclass(frozen=True)
class ViewerStatus:
    mode: str  # mirror / sim
    target: str | None  # real / naoqi-sim / virtual; None until NAOqi first connects
    naoqi_version: str | None
    robot: str | None  # "NAO V5"; None until known
    robot_color: (
        str | None
    )  # the colour the robot names, "RedP185C"; None if it names none
    url: str
    variant: str  # placeholder / aldebaran
    robot_model: str  # the robot the window draws: nao / pepper
    rate: float  # pose updates per second
    pose_seq: int
    data_age: float | None  # s; None before the first sample


@dataclass(frozen=True)
class TouchEvent:
    """A double-click on a touch zone in the window (viewer.md, Touch by double-click)."""

    sensor: str  # as ALTouch names it: "Head/Touch/Front", "ChestBoard/Button"
    zone: str  # the zone geom: "touch_Head_Front"


ViewerEvent = TouchEvent  # a union as more events come
EventHook = Callable[[ViewerEvent], None]


def _event(header: protocol.Header) -> ViewerEvent | None:
    """The event a message carries, or None for one this client does not know."""
    sensor, zone = header.get("sensor"), header.get("zone")
    if (
        header.get("event") == "touch"
        and isinstance(sensor, str)
        and isinstance(zone, str)
    ):
        return TouchEvent(sensor, zone)
    return None


# Status fields added within protocol 2, and their value from a viewer process that doesn't
# send them (one from before Pepper draws a NAO).
_ADDED_STATUS: dict[str, Any] = {
    "robot": None,
    "robot_color": None,
    "robot_model": "nao",
}


def _floats(value: Any) -> Any:
    """A position, quaternion, size or colour as JSON: numbers and sequences of them."""
    if value is None or isinstance(value, int | float):
        return value
    try:
        return [float(v) for v in value]
    except (TypeError, ValueError):
        return value  # the viewer process refuses it with a PropError naming it


class PropsClient:
    """The props of a sim-mode viewer (props.md): each call is one request, serialized with the
    viewer's other calls. Poses are in the scene's frame: a position (m) and a rotation (w, x, y,
    z quaternion), identity by default."""

    def __init__(self, viewer: "NaoqiViewer") -> None:
        self._viewer = viewer

    def list(self) -> dict[str, PropState]:
        header, _ = self._viewer._prop_request("props")
        return {s["name"]: PropState.from_dict(s) for s in header["props"]}

    def spawn(
        self,
        kind: Kind,
        pos: Any,
        *,
        name: str | None = None,
        quat: Any = None,
        duration: float = 0.0,
        shape: Shape = "sphere",
        size: Any = DEFAULT_OBJECT_SIZE,
        color: Any = DEFAULT_OBJECT_COLOR,
    ) -> PropState:
        fields: dict[str, Any] = {
            "kind": kind,
            "pos": _floats(pos),
            "duration": duration,
        }
        if name is not None:
            fields["name"] = name
        if quat is not None:
            fields["quat"] = _floats(quat)
        if kind == "object":
            fields.update(shape=shape, size=_floats(size), color=_floats(color))
        header, _ = self._viewer._prop_request("prop_spawn", **fields)
        return PropState.from_dict(header["prop"])

    def place(
        self,
        name: str,
        pos: Any = None,
        quat: Any = None,
        *,
        duration: float = 0.0,
    ) -> PropState:
        fields: dict[str, Any] = {"name": name, "duration": duration}
        if pos is not None:
            fields["pos"] = _floats(pos)
        if quat is not None:
            fields["quat"] = _floats(quat)
        header, _ = self._viewer._prop_request("prop_place", **fields)
        return PropState.from_dict(header["prop"])

    def despawn(self, name: str) -> PropState:
        header, _ = self._viewer._prop_request("prop_despawn", name=name)
        return PropState.from_dict(header["prop"])

    def clear(self) -> dict[str, PropState]:
        header, _ = self._viewer._prop_request("props_clear")
        return {s["name"]: PropState.from_dict(s) for s in header["props"]}


def _viewer_command(config: NaoqiViewerConfig) -> list[str]:
    """The command running the viewer process (tests replace it with a fake viewer process)."""
    if sys.platform == "darwin" and not config.headless:
        # MuJoCo's window must run on the main thread of an mjpython process on macOS.
        python = Path(sys.executable).with_name("mjpython")
        if not python.exists():
            raise LaunchError(
                f"MuJoCo's window needs mjpython on macOS, and there is none next to {sys.executable}; "
                "it comes with the mujoco package, so install naoqi-viewer into this Python environment"
            )
    else:
        python = Path(sys.executable)
    return [
        str(python),
        "-m",
        "naoqi_viewer.viewer_process",
        json.dumps(config.to_dict()),
    ]


def _viewer_env(config: NaoqiViewerConfig) -> dict[str, str]:
    """The viewer process's environment: ours, with its pipes in UTF-8.

    Its output is read as UTF-8 whatever the locale (Windows' is a legacy code page that can't
    print every path). A headless viewer on Linux renders through EGL unless MUJOCO_GL says
    otherwise: with Mesa's software device it needs no display and no GPU.
    """
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    if config.headless and sys.platform == "linux" and "MUJOCO_GL" not in os.environ:
        env["MUJOCO_GL"] = "egl"
    return env


def _next_line(output: "_ProcessOutput", timeout: float | None) -> str | None:
    """The next protocol line (None: the process exited without one). Raises queue.Empty past
    `timeout`; without one, waits in slices so that Ctrl-C interrupts it."""
    if timeout is not None:
        return output.protocol_line.get(timeout=timeout)
    while True:
        try:
            return output.protocol_line.get(timeout=_WAIT_SLICE)
        except queue.Empty:
            continue


class _ProcessOutput:
    """Drains the viewer process's stdout and stderr on threads; relays stderr to logging."""

    def __init__(self, process: subprocess.Popen[str]) -> None:
        self.protocol_line: queue.Queue[str | None] = queue.Queue()
        self._tail: deque[str] = deque(maxlen=_STDERR_TAIL_LINES)
        assert process.stdout is not None and process.stderr is not None
        self._stdout = threading.Thread(
            target=self._read_stdout, args=(process.stdout,), daemon=True
        )
        self._stderr = threading.Thread(
            target=self._read_stderr, args=(process.stderr,), daemon=True
        )
        self._stdout.start()
        self._stderr.start()

    def stderr_tail(self, wait: float = 0.0) -> str:
        """The last stderr lines, after waiting up to `wait` s for the stream to end."""
        self._stderr.join(wait)
        return "\n".join(self._tail)

    def _read_stdout(self, stream: IO[str]) -> None:
        # libqi writes its own log lines to stdout, so the robot, ready and error lines aren't
        # necessarily the first ones: pick them out and relay everything else.
        announced = False
        for raw in stream:
            line = raw.rstrip("\n")
            if not announced and line.startswith(protocol.ROBOT_PREFIX):
                self.protocol_line.put(line)
            elif not announced and line.startswith(
                (protocol.READY_PREFIX, protocol.ERROR_PREFIX)
            ):
                self.protocol_line.put(line)
                announced = True
            else:
                _process_log.debug("%s", line)
        if not announced:
            self.protocol_line.put(None)  # exited without a word

    def _read_stderr(self, stream: IO[str]) -> None:
        for raw in stream:
            line = raw.rstrip("\n")
            self._tail.append(line)
            level_name, _, message = line.partition(" ")
            level = _LEVELS.get(level_name)
            if level is None:  # MuJoCo's or qi's own prints, a native crash
                _process_log.debug("%s", line)
            else:
                _process_log.log(level, "%s", message)


def _stop_process(process: subprocess.Popen[str], grace: float) -> None:
    try:
        process.wait(grace)
        return
    except subprocess.TimeoutExpired:
        process.terminate()
    try:
        process.wait(_KILL_TIMEOUT)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def _with_stderr(message: str, output: _ProcessOutput) -> str:
    tail = output.stderr_tail(wait=1.0)
    return f"{message}\n--- viewer process stderr ---\n{tail}" if tail else message


_Answer = tuple[protocol.Header, bytearray]


class _Connection:
    """The control connection to a viewer process. A reader thread sorts what it reads: an answer
    goes to the request waiting for it, an event to a second thread that calls `on_event`, so a
    callback may make requests of its own."""

    def __init__(self, sock: socket.socket, on_event: EventHook | None) -> None:
        self._sock = sock
        self._on_event = on_event
        self._answers: queue.Queue[_Answer | None] = queue.Queue()  # None: closed
        self._events: queue.Queue[protocol.Header | None] = queue.Queue()
        self._reader = threading.Thread(
            target=self._read, name="naoqi-viewer-reader", daemon=True
        )
        self._dispatcher = threading.Thread(
            target=self._dispatch, name="naoqi-viewer-events", daemon=True
        )
        self._reader.start()
        self._dispatcher.start()

    def request(
        self,
        header: protocol.Header,
        timeout: float | None = None,
        payload: bytes = b"",
    ) -> _Answer:
        """Send a request and wait for its answer; EOFError once the connection has closed.
        Requests are one at a time: the caller serializes them."""
        protocol.write_message(self._sock, header, payload)
        try:
            answer = self._answers.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutError(f"no answer to {header.get('op')}") from None
        if answer is None:
            self._answers.put(None)  # for whoever asks next
            raise EOFError("connection closed")
        return answer

    def close(self) -> None:
        try:
            self._sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass  # already closed by the peer
        self._sock.close()
        self._reader.join(_JOIN_TIMEOUT)
        if threading.current_thread() is not self._dispatcher:  # close() from on_event
            self._dispatcher.join(_JOIN_TIMEOUT)

    def _read(self) -> None:
        try:
            while True:
                header, payload = protocol.read_message(self._sock)
                if "event" in header:
                    self._events.put(header)
                else:
                    self._answers.put((header, payload))
        except (OSError, EOFError, ValueError):
            pass  # closed, by us or by the viewer process
        finally:
            self._answers.put(None)
            self._events.put(None)

    def _dispatch(self) -> None:
        while (header := self._events.get()) is not None:
            event = _event(header)
            if event is None:
                _log.debug("ignoring an event this client does not know: %s", header)
            elif self._on_event is not None:
                try:
                    self._on_event(event)
                except Exception:  # noqa: BLE001  # a caller's callback: log it, keep delivering
                    _log.exception("on_event raised for %s", event)


@dataclass
class _Running:
    """A launched viewer process and the connection to it."""

    process: subprocess.Popen[str]
    connection: _Connection | None
    output: _ProcessOutput
    robot: str | None = None  # the robot the viewer process said it draws


class NaoqiViewer:
    """A viewer on a NAO, built from a `NaoqiViewerConfig`; `launch()` opens its window.

    The constructor has no side effects. One NaoqiViewer is one window: `launch()` again after the
    window was closed opens a new one. Calls from several threads are serialized.

    `on_event` receives what the person at the window does to the robot (a `TouchEvent`), on a
    thread of the client's own, one event at a time, in order (api.md, Events).
    """

    def __init__(
        self,
        config: NaoqiViewerConfig | None = None,
        *,
        on_event: EventHook | None = None,
    ) -> None:
        self._config = config if config is not None else NaoqiViewerConfig()
        self._on_event = on_event
        self._running: _Running | None = None
        self._lock = threading.Lock()
        self._next_id = 0

    @classmethod
    def from_dict(cls, data: Any, *, on_event: EventHook | None = None) -> Self:
        return cls(NaoqiViewerConfig.from_dict(data), on_event=on_event)

    @classmethod
    def from_json(cls, text: str, *, on_event: EventHook | None = None) -> Self:
        return cls(NaoqiViewerConfig.from_json(text), on_event=on_event)

    @classmethod
    def from_json_file(
        cls, path: str | Path, *, on_event: EventHook | None = None
    ) -> Self:
        return cls(NaoqiViewerConfig.from_json_file(path), on_event=on_event)

    @property
    def config(self) -> NaoqiViewerConfig:
        return self._config

    def launch(self) -> None:
        """Start the viewer process; return once its window is up (headless: once it renders).

        With `world.robot` "auto" the viewer first waits for NAOqi to name its robot (no limit
        unless `robot_timeout_s`), the wait showing in the viewer's log; with a robot named in the
        config it returns even if NAOqi is unreachable, the viewer reconnecting. Raises LaunchError
        if the viewer process can't start (missing scene file or meshes, no display, no offscreen
        OpenGL for a headless viewer, no robot or no window in time), and RuntimeError if this
        viewer is already running. Interrupted, it stops the viewer process before re-raising.
        """
        if self.running:
            raise RuntimeError(
                "this viewer is already running; close() it first, or use another NaoqiViewer"
            )
        self.close()  # drop what's left of a previous run
        config = self._config
        timeout = config.launch_timeout_s
        process = subprocess.Popen(
            _viewer_command(config),
            env=_viewer_env(config),
            # Never written to: it closes when this process ends, which a viewer still waiting
            # for its robot takes as the caller gone.
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            encoding="utf-8",
            errors="replace",  # libqi's own log lines are not ours to trust
            bufsize=1,
        )
        output = _ProcessOutput(process)
        robot: str | None = None
        waits_for_robot = config.world.robot == "auto"
        try:
            # First the robot (the process starting counts in the launch timeout), then the window.
            first: float | None = timeout
            if waits_for_robot:
                first = (
                    None
                    if config.robot_timeout_s is None
                    else config.robot_timeout_s + timeout
                )
            line = _next_line(output, first)
            if line is not None and line.startswith(protocol.ROBOT_PREFIX):
                robot = line.removeprefix(protocol.ROBOT_PREFIX).strip()
                line = _next_line(output, timeout)
        except queue.Empty:
            _stop_process(process, grace=0)
            if robot is None and waits_for_robot:
                message = (
                    f"no robot within {config.robot_timeout_s:g} s: NAOqi at "
                    f"{config.naoqi.url} didn't answer"
                )
            else:
                message = f"the viewer process wasn't ready within {timeout:g} s"
            raise LaunchError(_with_stderr(message, output)) from None
        except BaseException:  # Ctrl-C while waiting: the viewer process goes with us
            _stop_process(process, grace=0)
            raise
        if line is None or not line.startswith(protocol.READY_PREFIX):
            _stop_process(process, grace=_KILL_TIMEOUT)
            if line is None:
                message = f"the viewer process exited (code {process.returncode}) before it was ready"
            else:
                message = line.removeprefix(protocol.ERROR_PREFIX).strip()
            raise LaunchError(_with_stderr(message, output))

        fields = dict(field.split("=", 1) for field in line.split()[1:])
        connection = socket.create_connection(
            ("127.0.0.1", int(fields["port"])), timeout=timeout
        )
        connection.settimeout(None)
        with self._lock:
            self._running = _Running(
                process, _Connection(connection, self._on_event), output, robot
            )
        try:
            hello, _ = self._request("hello")
        except (ViewerClosed, RuntimeError) as exc:
            self.close()
            raise LaunchError(
                _with_stderr(f"the viewer process didn't answer hello: {exc}", output)
            ) from exc
        if hello.get("protocol") != protocol.PROTOCOL:
            self.close()
            raise LaunchError(
                f"the viewer process speaks protocol {hello.get('protocol')}, not {protocol.PROTOCOL}"
            )

    def camera_frame(self, camera: Camera, width: int, height: int) -> CameraFrame:
        """Render what a head camera sees in the simulated world (sim mode only)."""
        if self._config.mode != "sim":
            raise ModeError(
                "camera_frame is only available in sim mode; a real robot's cameras are served by ALVideoDevice"
            )
        if camera not in ("top", "bottom"):
            raise ValueError(f"unknown camera {camera!r}; expected 'top' or 'bottom'")
        header, payload = self._request(
            "camera_frame", camera=camera, width=width, height=height
        )
        image = np.frombuffer(payload, dtype=header["dtype"]).reshape(header["shape"])
        return CameraFrame(
            image, header["camera"], header["pose_seq"], header["pose_age"]
        )

    def set_screen(self, image: np.ndarray) -> bool:
        """Show `image` on the robot's screen in the window, a Pepper's tablet (sim mode only,
        screen.md): RGB, (height, width, 3) uint8, row 0 at the top, any size up to 4096 a side,
        scaled to the screen's texture (640 x 400). Returns whether it is shown: False for a
        robot without a screen, or a viewer without a window."""
        if self._config.mode != "sim":
            raise ModeError(
                "set_screen is only available in sim mode: a real robot's tablet shows itself"
            )
        image = np.ascontiguousarray(image, dtype=np.uint8)
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError(
                f"a screen picture is (height, width, 3), not {image.shape}"
            )
        header, _ = self._request(
            "screen", shape=list(image.shape), body=image.tobytes()
        )
        return bool(header.get("shown"))

    @property
    def props(self) -> PropsClient:
        """The props of the simulated world (sim mode only, props.md)."""
        return PropsClient(self)

    def _prop_request(
        self, op: str, **fields: Any
    ) -> tuple[protocol.Header, bytearray]:
        if self._config.mode != "sim":
            raise ModeError(
                "props are only available in sim mode: a real robot's cameras cannot see them"
            )
        return self._request(op, **fields)

    def status(self) -> ViewerStatus:
        header, _ = self._request("status")
        fields: dict[str, Any] = {
            name: header.get(name, _ADDED_STATUS[name])
            if name in _ADDED_STATUS
            else header[name]
            for name in ViewerStatus.__dataclass_fields__
        }
        return ViewerStatus(**fields)

    def wait(self, timeout: float | None = None) -> bool:
        """Wait for the viewer to exit (its window closed); True once it has, or if never launched."""
        running = self._running
        if running is None:
            return True
        try:
            running.process.wait(timeout)
        except subprocess.TimeoutExpired:
            return False
        return True

    @property
    def running(self) -> bool:
        running = self._running
        return running is not None and running.process.poll() is None

    def close(self) -> None:
        """Stop the viewer: ask it to exit, then terminate it if it doesn't within 5 s. Harmless
        when it isn't running."""
        with self._lock:
            running, self._running = self._running, None
        if running is None:
            return
        if running.connection is not None:
            try:
                running.connection.request({"op": "stop", "id": 0}, _STOP_TIMEOUT)
            except (OSError, EOFError):
                pass  # already gone, or not answering: terminated below
            running.connection.close()
        _stop_process(running.process, grace=_STOP_TIMEOUT)
        if running.process.stdin is not None:
            running.process.stdin.close()

    def __enter__(self) -> Self:
        if not self.running:
            self.launch()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()

    def _request(
        self, op: str, *, body: bytes = b"", **fields: Any
    ) -> tuple[protocol.Header, bytearray]:
        with self._lock:
            running = self._running
            if running is None or running.connection is None:
                raise ViewerClosed("the viewer isn't running; launch() it first")
            self._next_id += 1
            try:
                header, payload = running.connection.request(
                    {"op": op, "id": self._next_id, **fields}, payload=body
                )
            except (OSError, EOFError) as exc:
                running.connection.close()
                running.connection = None
                raise ViewerClosed("the viewer has exited") from exc
        if not header.get("ok"):
            error = header.get("error")
            if error == "mode":
                raise ModeError(f"{op} isn't available in {self._config.mode} mode")
            if isinstance(error, str) and error.startswith("prop: "):
                raise PropError(error.removeprefix("prop: "))
            raise RuntimeError(f"the viewer refused {op}: {error}")
        return header, payload
