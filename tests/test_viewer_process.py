import json
import os
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Iterator
from dataclasses import dataclass, replace
from pathlib import Path
from typing import NoReturn

import mujoco
import numpy as np
import pytest
from mock_naoqi import PEPPER_KEYS, MockNaoqi

from naoqi_viewer import (
    NaoqiSettings,
    NaoqiViewer,
    NaoqiViewerConfig,
    WorldSettings,
    client,
    protocol,
    viewer_process,
)
from naoqi_viewer.cameras import CameraSource
from naoqi_viewer.meshes import ShellPainter
from naoqi_viewer.model import NaoPose, PoseWriter, load_world
from naoqi_viewer.screen import Screen
from naoqi_viewer.source import Sample, TargetInfo
from naoqi_viewer.viewer_process import OffscreenRenderer, RequestServer, main

URL = "tcp://127.0.0.1:9559"


def no_offscreen_gl(reason: str) -> NoReturn:
    """Skip a test that needs offscreen OpenGL, or fail it where the run requires it (CI sets
    NAOQI_VIEWER_REQUIRE_OFFSCREEN_GL=1, so a runner that lost its GL fails instead of passing)."""
    if os.environ.get("NAOQI_VIEWER_REQUIRE_OFFSCREEN_GL"):
        pytest.fail(f"offscreen OpenGL is required on this run, and {reason}")
    pytest.skip(reason)


@dataclass
class FakeSource:
    info: TargetInfo | None = None
    sample: Sample | None = None

    def latest(self) -> Sample | None:
        return self.sample

    def rate(self) -> float:
        return 48.0

    def close(self) -> None:
        pass


def stub_render(
    model: mujoco.MjModel, data: mujoco.MjData, camera: str, width: int, height: int
) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[..., 2] = 1 if camera == "CameraTop" else 2
    return image


@pytest.fixture(scope="module")
def world() -> mujoco.MjModel:
    return load_world("table", variant="placeholder")


# An age is computed as `monotonic() - (monotonic() - x)`. When both reads fall in the same
# clock step (about 15.6 ms on Windows), the result is x minus a float rounding error, so a
# lower bound of exactly x fails for no real reason.
CLOCK_SLACK_S = 1e-6


class Harness:
    """A RequestServer with its render loop driven by hand, and the caller's socket."""

    def __init__(
        self,
        world: mujoco.MjModel,
        mode: str,
        accept_timeout: float = 5.0,
        props: bool = False,
        screen: Screen | None = None,
    ) -> None:
        self.model, self.data = world, mujoco.MjData(world)
        self.source = FakeSource()
        self.sample: Sample | None = None
        self.announced: list[str] = []
        self.server = RequestServer(
            socket.create_server(("127.0.0.1", 0)),
            mode=mode,
            url=URL,
            variant="placeholder",
            source=self.source,
            render=stub_render if mode == "sim" else None,
            props=props,
            screen=screen,
            accept_timeout=accept_timeout,
            announce=self.announced.append,
        )
        self.caller: socket.socket | None = None

    def frame(self) -> None:
        self.server.on_frame(self.model, self.data, self.sample)

    def connect(self) -> socket.socket:
        self.frame()  # the first frame announces readiness and starts accepting
        self.caller = socket.create_connection(("127.0.0.1", self.server.port))
        return self.caller

    def request(
        self, payload: bytes = b"", **header: object
    ) -> tuple[protocol.Header, bytearray]:
        assert self.caller is not None
        protocol.write_message(self.caller, header, payload)
        # Requests are answered on the render loop: run frames until the reply is there.
        self.caller.settimeout(0.01)
        deadline = time.monotonic() + 5
        while True:
            self.frame()
            try:
                self.caller.recv(1, socket.MSG_PEEK)
                break
            except TimeoutError:
                if time.monotonic() > deadline:
                    raise AssertionError("no reply") from None
        self.caller.settimeout(None)
        return protocol.read_message(self.caller)

    def close(self) -> None:
        if self.caller is not None:
            self.caller.close()
        self.server.close()


@pytest.fixture
def sim(world: mujoco.MjModel) -> Iterator[Harness]:
    harness = Harness(world, "sim")
    harness.connect()
    yield harness
    harness.close()


def test_ready_line_on_the_first_frame_only(world: mujoco.MjModel):
    harness = Harness(world, "mirror")
    try:
        assert harness.announced == []
        harness.frame()
        harness.frame()
        assert harness.announced == [
            f"NAOQI_VIEWER_READY port={harness.server.port} protocol=3"
        ]
    finally:
        harness.close()


def test_hello_and_status(sim: Harness):
    header, _ = sim.request(op="hello", id=1)
    assert header["ok"] and header["id"] == 1
    assert (header["protocol"], header["mode"]) == (3, "sim")

    header, _ = sim.request(op="status", id=2)
    assert (
        header["target"],
        header["naoqi_version"],
        header["data_age"],
        header["pose_seq"],
    ) == (None, None, None, 0)

    sim.source.info = TargetInfo(URL, "naoqi-sim", "0.3.0", "Nao", "6.0.0")
    sim.source.sample = Sample(
        9,
        NaoPose({}, (0.0, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0)),
        None,
        time.monotonic() - 0.05,
    )
    header, _ = sim.request(op="status", id=3)
    assert (
        header["mode"],
        header["target"],
        header["naoqi_version"],
        header["url"],
    ) == ("sim", "naoqi-sim", "0.3.0", URL)
    assert (header["robot"], header["robot_color"]) == ("NAO V6", None)
    assert (header["variant"], header["rate"], header["pose_seq"]) == (
        "placeholder",
        48.0,
        9,
    )
    assert 0.05 - CLOCK_SLACK_S <= header["data_age"] < 1.0


def test_camera_frame_reports_the_pose_it_was_rendered_with(sim: Harness):
    header, payload = sim.request(
        op="camera_frame", id=4, camera="bottom", width=64, height=48
    )
    assert header["ok"] and (header["pose_seq"], header["pose_age"]) == (0, None)
    image = np.frombuffer(payload, dtype=header["dtype"]).reshape(header["shape"])
    assert image.shape == (48, 64, 3) and image[0, 0, 2] == 2  # CameraBottom

    sim.sample = Sample(
        5,
        NaoPose({}, (0.0, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0)),
        None,
        time.monotonic() - 0.03,
    )
    header, _ = sim.request(op="camera_frame", id=5, camera="top", width=64, height=48)
    assert header["pose_seq"] == 5 and 0.03 - CLOCK_SLACK_S <= header["pose_age"] < 1.0


def test_bad_camera_requests_are_refused(sim: Harness):
    header, _ = sim.request(op="camera_frame", id=6, camera="left", width=64, height=48)
    assert not header["ok"] and "left" in header["error"]
    header, _ = sim.request(op="camera_frame", id=7, camera="top", width=0, height=48)
    assert not header["ok"] and "size" in header["error"]


def test_mirror_mode_refuses_camera_frames(world: mujoco.MjModel):
    harness = Harness(world, "mirror")
    try:
        harness.connect()
        header, payload = harness.request(
            op="camera_frame", id=1, camera="top", width=64, height=48
        )
        assert (header["ok"], header["error"], payload) == (False, "mode", b"")
    finally:
        harness.close()


def test_unknown_ops_are_refused_without_closing_the_connection(sim: Harness):
    header, _ = sim.request(op="touch", id=8)
    assert not header["ok"] and "touch" in header["error"]
    header, _ = sim.request(op="hello", id=9)
    assert header["ok"]
    assert not sim.server.stop.is_set()


def test_requests_wait_for_the_render_loop(sim: Harness):
    assert sim.caller is not None
    protocol.write_message(sim.caller, {"op": "hello", "id": 10})
    time.sleep(0.1)
    sim.caller.settimeout(0.05)
    with pytest.raises(TimeoutError):
        sim.caller.recv(1, socket.MSG_PEEK)
    sim.caller.settimeout(None)
    sim.frame()
    header, _ = protocol.read_message(sim.caller)
    assert header["id"] == 10


def test_stop_answers_then_stops(sim: Harness):
    header, _ = sim.request(op="stop", id=11)
    assert header["ok"]
    assert sim.server.stop.is_set()


def test_the_caller_closing_its_connection_stops_the_viewer(sim: Harness):
    assert sim.caller is not None
    sim.caller.close()
    sim.caller = None
    assert sim.server.stop.wait(5)


def test_no_caller_within_the_timeout_stops_the_viewer(world: mujoco.MjModel):
    harness = Harness(world, "mirror", accept_timeout=0.2)
    try:
        harness.frame()
        assert harness.server.stop.wait(5)
    finally:
        harness.close()


def test_offscreen_renderer_sees_the_table_from_both_cameras(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, NaoPose({}, (0.0, 0.0, 0.3332), (1.0, 0.0, 0.0, 0.0)))
    renderer = OffscreenRenderer()
    try:
        try:
            top = renderer(
                world, data, "CameraTop", 800, 600
            )  # larger than the default buffer
        except Exception as exc:  # noqa: BLE001
            no_offscreen_gl(f"no OpenGL for offscreen rendering here: {exc}")
        bottom = renderer(world, data, "CameraBottom", 320, 240)
    finally:
        renderer.close()
    assert top.shape == (600, 800, 3) and bottom.shape == (240, 320, 3)
    # The bottom camera looks down at the table: much of its image is the table's wood color.
    wood = np.array([0.62, 0.45, 0.3]) * 255
    near_wood = np.linalg.norm(bottom.astype(float) - wood, axis=2) < 60
    assert near_wood.mean() > 0.2
    assert top.std() > 10  # not blank


def test_offscreen_frames_show_the_shell_once_painted(world: mujoco.MjModel):
    # A painter over the whole floor texture stands in for the atlas: what is tested is that
    # the renderers upload it again after a paint, as the window does.
    checker = mujoco.mj_name2id(world, mujoco.mjtObj.mjOBJ_TEXTURE, "checker")
    whole = np.ones((world.tex_height[checker], world.tex_width[checker]), dtype=bool)
    painter = ShellPainter(world, {checker: (whole, ~whole)})
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, NaoPose({}, (0.0, 0.0, 0.3332), (1.0, 0.0, 0.0, 0.0)))
    renderer = OffscreenRenderer(painter)
    try:
        try:
            before = renderer(world, data, "CameraBottom", 160, 120)
        except Exception as exc:  # noqa: BLE001
            no_offscreen_gl(f"no OpenGL for offscreen rendering here: {exc}")
        painter.paint("red")
        after = renderer(world, data, "CameraBottom", 160, 120)
    finally:
        renderer.close()

    def reddish(image: np.ndarray) -> float:
        pixels = image.astype(int)
        return float(((pixels[..., 0] > 120) & (pixels[..., 1] < 60)).mean())

    # The table's objects are red already; the painted floor adds a good deal more.
    assert reddish(after) > reddish(before) + 0.05


def test_an_invalid_config_is_a_startup_error(capsys: pytest.CaptureFixture[str]):
    assert main(['{"naoqi": {"rate_hz": 0}}']) == 1
    out = capsys.readouterr().out.strip()
    assert out.startswith("NAOQI_VIEWER_ERROR invalid viewer config: naoqi.rate_hz")


def test_a_missing_scene_file_is_a_startup_error(
    capsys: pytest.CaptureFixture[str], tmp_path
):
    missing = tmp_path / "lab.xml"
    assert main([json.dumps({"world": {"scene": str(missing)}})]) == 1
    assert (
        capsys.readouterr().out.strip()
        == f"NAOQI_VIEWER_ERROR scene file not found: {missing}"
    )


def test_a_headless_viewer_that_cannot_render_is_a_startup_error(
    capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
):
    def no_gl(model: mujoco.MjModel, renderer: OffscreenRenderer) -> None:
        raise RuntimeError("no OpenGL context")

    monkeypatch.setattr(viewer_process, "_check_offscreen", no_gl)
    monkeypatch.setenv("MUJOCO_GL", "egl")
    # The robot named, so the viewer doesn't wait for a NAOqi first.
    assert main(['{"mode": "sim", "headless": true, "world": {"robot": "nao"}}']) == 1
    out = capsys.readouterr().out.strip()
    assert out.splitlines()[0] == "NAOQI_VIEWER_ROBOT nao"
    assert out.splitlines()[1].startswith(
        "NAOQI_VIEWER_ERROR a headless viewer cannot render offscreen with MUJOCO_GL=egl "
        "(RuntimeError: no OpenGL context)"
    )
    assert "libegl1 libopengl0 libgl1-mesa-dri" in out


def test_the_camera_source_exists_only_with_cameras_display(
    mock_naoqi: tuple[str, MockNaoqi], monkeypatch: pytest.MonkeyPatch
):
    url, mock = mock_naoqi
    seen: list[object] = []

    def fake_run(model: mujoco.MjModel, source: object, **kwargs: object) -> None:
        cameras = kwargs.get("cameras")
        seen.append(cameras)
        if cameras is not None:  # the window would run here: let the source subscribe
            deadline = time.monotonic() + 5
            while not mock.subscribers():
                assert time.monotonic() < deadline, "the camera source never subscribed"
                time.sleep(0.02)

    monkeypatch.setattr(viewer_process, "run", fake_run)
    assert main([json.dumps({"naoqi": {"url": url}})]) == 0
    assert seen == [None]
    assert not [c for c in mock.calls if c[0] == "ALVideoDevice"]

    assert main([json.dumps({"naoqi": {"url": url}, "cameras_display": True})]) == 0
    assert isinstance(seen[1], CameraSource)
    assert mock.subscribers() == []  # closed, and unsubscribed, with the viewer


# --- A real headless viewer process -------------------------------------------------

_PROBE = """
import mujoco
model = mujoco.MjModel.from_xml_string("<mujoco><worldbody><geom size='.1'/></worldbody></mujoco>")
renderer = mujoco.Renderer(model, 48, 64)
renderer.update_scene(mujoco.MjData(model))
renderer.render()
"""


def headless_config(url: str) -> NaoqiViewerConfig:
    return NaoqiViewerConfig(
        mode="sim",
        headless=True,
        naoqi=NaoqiSettings(url=url),
        world=WorldSettings(scene="table", variant="placeholder"),
    )


@pytest.fixture(scope="module")
def offscreen_gl() -> None:
    """Skip unless this machine renders offscreen with the environment launch() gives a viewer."""
    env = client._viewer_env(headless_config("tcp://127.0.0.1:9559")) or dict(
        os.environ
    )
    result = subprocess.run(
        [sys.executable, "-c", _PROBE],
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    if result.returncode != 0:
        tail = result.stderr.strip().splitlines()[-1:] or ["no output"]
        no_offscreen_gl(
            f"no offscreen OpenGL here ({tail[0]}); on Linux install libegl1 libopengl0 libgl1-mesa-dri"
        )


def wait_for_pose(viewer: NaoqiViewer, after: int = 0) -> int:
    deadline = time.monotonic() + 10
    while (seq := viewer.status().pose_seq) <= after:
        assert time.monotonic() < deadline, "no pose from the mock NAOqi"
        time.sleep(0.05)
    return seq


def _free_url() -> str:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return f"tcp://127.0.0.1:{sock.getsockname()[1]}"


@pytest.mark.usefixtures("offscreen_gl")
def test_a_headless_viewer_on_a_pepper_draws_a_pepper():
    mock = MockNaoqi(target="naoqi-sim", robot=PEPPER_KEYS, body="pepper").start()
    try:
        mock.set_pose({"HeadPitch": 0.3, "KneePitch": 0.2})
        with NaoqiViewer(headless_config(mock.url)) as viewer:
            wait_for_pose(viewer)
            status = viewer.status()
            assert (status.robot_model, status.robot) == (
                "pepper",
                "Pepper (body 1.1.0)",
            )
            frame = viewer.camera_frame("top", 320, 240)
            assert frame.image.std() > 10  # its own head cameras render
    finally:
        mock.close()


@pytest.mark.usefixtures("offscreen_gl")
def test_a_target_naming_no_robot_draws_a_nao(mock_naoqi: tuple[str, MockNaoqi]):
    url, _ = mock_naoqi  # a desktop naoqi-bin: no RobotConfig/ keys
    with NaoqiViewer(headless_config(url)) as viewer:
        assert viewer.status().robot_model == "nao"


@pytest.mark.usefixtures("offscreen_gl")
def test_launch_waits_for_naoqi_before_the_viewer_opens():
    mock = MockNaoqi(robot=PEPPER_KEYS, body="pepper")
    mock.url = _free_url()
    viewer = NaoqiViewer(headless_config(mock.url))
    launched = threading.Event()
    thread = threading.Thread(target=lambda: (viewer.launch(), launched.set()))
    thread.start()
    try:
        assert not launched.wait(2.0)  # no NAOqi yet: no viewer
        mock.start()
        assert launched.wait(30), "launch() did not return once NAOqi answered"
        assert viewer.status().robot_model == "pepper"
    finally:
        thread.join(30)
        viewer.close()
        mock.close()


@pytest.mark.usefixtures("offscreen_gl")
def test_a_named_robot_opens_without_naoqi():
    config = replace(
        headless_config(_free_url()),
        world=WorldSettings(scene="table", variant="placeholder", robot="pepper"),
    )
    with NaoqiViewer(config) as viewer:
        status = viewer.status()
        assert (status.robot_model, status.target, status.pose_seq) == (
            "pepper",
            None,
            0,
        )


@pytest.mark.usefixtures("offscreen_gl")
def test_a_headless_viewer_serves_frames_that_follow_the_robot(
    mock_naoqi: tuple[str, MockNaoqi],
):
    url, mock = mock_naoqi
    mock.set_pose({"HeadYaw": 0.0, "HeadPitch": 0.2})
    with NaoqiViewer(headless_config(url)) as viewer:
        seq = wait_for_pose(viewer)
        status = viewer.status()
        assert (status.mode, status.target, status.variant) == (
            "sim",
            "virtual",
            "placeholder",
        )
        top = viewer.camera_frame("top", 640, 480)
        before = viewer.camera_frame("bottom", 320, 240)
        assert top.image.shape == (480, 640, 3) and before.image.shape == (240, 320, 3)
        assert top.image.std() > 10 and before.image.std() > 10  # not blank
        assert before.pose_seq >= seq

        mock.set_pose({"HeadYaw": 0.8})
        moved = viewer.camera_frame("bottom", 320, 240)
        deadline = time.monotonic() + 5
        while np.abs(moved.image.astype(int) - before.image.astype(int)).mean() <= 5:
            assert time.monotonic() < deadline, "the frame did not turn with the head"
            time.sleep(0.05)
            moved = viewer.camera_frame("bottom", 320, 240)
        assert moved.pose_seq > before.pose_seq
    assert viewer.wait(timeout=5)  # close() ended the headless viewer process


@pytest.mark.usefixtures("offscreen_gl")
def test_a_headless_viewers_camera_sees_a_spawned_prop_until_it_is_despawned(
    mock_naoqi: tuple[str, MockNaoqi],
):
    url, _ = mock_naoqi
    config = replace(
        headless_config(url), world=WorldSettings(scene="empty", variant="placeholder")
    )

    def red_pixels(viewer: NaoqiViewer) -> int:
        image = viewer.camera_frame("top", 320, 240).image.astype(int)
        return int(
            ((image[..., 0] > 150) & (image[..., 1] < 80) & (image[..., 2] < 80)).sum()
        )

    with NaoqiViewer(config) as viewer:
        wait_for_pose(viewer)
        assert red_pixels(viewer) == 0
        ball = viewer.props.spawn("object", (1.5, 0.0, 0.45), size=0.1)
        assert red_pixels(viewer) > 50  # in the very next frame asked for
        viewer.props.despawn(ball.name)
        assert red_pixels(viewer) == 0


@pytest.fixture(scope="module")
def props_world() -> mujoco.MjModel:
    return load_world("empty", variant="placeholder", props=True)


@pytest.fixture
def props_sim(props_world: mujoco.MjModel) -> Iterator[Harness]:
    harness = Harness(props_world.__copy__(), "sim", props=True)
    harness.connect()
    yield harness
    harness.close()


def test_the_props_ops_drive_the_pool(props_sim: Harness):
    header, _ = props_sim.request(op="props", id=1)
    assert header["ok"] and len(header["props"]) == 12
    assert not any(p["visible"] for p in header["props"])

    header, _ = props_sim.request(
        op="prop_spawn",
        id=2,
        kind="object",
        pos=[1.5, 0, 0.4],
        size=0.1,
        color=[0, 1, 0],
    )
    assert header["ok"]
    prop = header["prop"]
    assert (prop["name"], prop["visible"], prop["pos"]) == (
        "object_1",
        True,
        [1.5, 0, 0.4],
    )
    model, data = props_sim.model, props_sim.data
    assert model.geom("object_1").rgba[3] == 1  # stepped before the reply
    assert data.xpos[model.body("object_1").id] == pytest.approx((1.5, 0, 0.4))

    header, _ = props_sim.request(
        op="prop_place", id=3, name="object_1", pos=[2, 0, 0.4]
    )
    assert header["prop"]["pos"] == [2, 0, 0.4]
    header, _ = props_sim.request(op="prop_despawn", id=4, name="object_1")
    assert header["prop"]["visible"] is False
    header, _ = props_sim.request(op="prop_spawn", id=5, kind="face", pos=[1, 0, 0.5])
    assert header["prop"]["image"] == "armstrong"
    header, _ = props_sim.request(op="props_clear", id=6)
    assert not any(p["visible"] for p in header["props"])


@pytest.mark.parametrize(
    ("request_fields", "error"),
    [
        ({"op": "prop_despawn", "name": "face_9"}, "prop: no prop 'face_9'"),
        ({"op": "prop_spawn", "kind": "object"}, "prop: prop_spawn needs kind and pos"),
        ({"op": "prop_spawn", "kind": "ghost", "pos": [1, 0, 0]}, "prop: kind must be"),
        (
            {"op": "prop_place", "name": "face_1", "speed": 2},
            "prop: unknown field(s) speed",
        ),
        ({"op": "prop_place"}, "prop: prop_place needs name"),
    ],
)
def test_bad_props_requests_are_refused_as_prop_errors(
    props_sim: Harness, request_fields: dict, error: str
):
    header, _ = props_sim.request(id=7, **request_fields)
    assert header["ok"] is False and header["error"].startswith(error)


def test_props_ops_are_refused_in_mirror_mode(world: mujoco.MjModel):
    harness = Harness(world, "mirror")
    harness.connect()
    try:
        header, _ = harness.request(op="props", id=1)
        assert (header["ok"], header["error"]) == (False, "mode")
    finally:
        harness.close()


def test_a_scene_using_a_props_name_is_a_startup_error(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
):
    scene = tmp_path / "clash.xml"
    scene.write_text(
        '<mujoco><worldbody><body name="face_2"><geom size="0.1"/></body></worldbody></mujoco>'
    )
    config = NaoqiViewerConfig(
        mode="sim",
        world=WorldSettings(scene=str(scene), variant="placeholder", robot="nao"),
    )
    assert main([json.dumps(config.to_dict())]) == 1
    assert "'face_2', a name reserved for the props pool" in capsys.readouterr().out


def test_a_viewer_that_gives_up_waiting_exits_cleanly():
    # It exits while its stdin watcher is still reading: the interpreter must not abort
    # closing stdin (SIGABRT, a crash report on macOS), only return the startup error.
    config = NaoqiViewerConfig(naoqi=NaoqiSettings(url=_free_url()), robot_timeout_s=1)
    process = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "naoqi_viewer.viewer_process",
            json.dumps(config.to_dict()),
        ],
        stdin=subprocess.PIPE,  # kept open, as launch() keeps it: the caller is still there
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        returncode = process.wait(timeout=30)
        assert process.stdout is not None and process.stderr is not None
        out, err = process.stdout.read(), process.stderr.read()
    finally:
        if process.stdin is not None:
            process.stdin.close()
        if process.poll() is None:
            process.kill()
    assert returncode == 1, err[-2000:]
    assert "NAOQI_VIEWER_ERROR no NAOqi at" in out
    assert "waiting for it" in err  # said while it waited


def test_a_touch_is_an_event_on_the_callers_connection_between_answers(sim: Harness):
    assert sim.caller is not None
    sim.request(op="hello", id=1)  # once answered, the server holds the connection
    sim.server.on_touch("touch_LHand_Back")
    sim.server.on_touch("touch_ChestBoard_Button")
    sim.caller.settimeout(5)
    assert protocol.read_message(sim.caller)[0] == {
        "event": "touch",
        "sensor": "LHand/Touch/Back",
        "zone": "touch_LHand_Back",
    }
    assert protocol.read_message(sim.caller)[0]["sensor"] == "ChestBoard/Button"
    header, _ = sim.request(op="hello", id=7)
    assert header["ok"] and header["id"] == 7


def test_a_peppers_bumper_touch_names_the_sensor_as_altouch_does():
    harness = Harness(load_world(variant="placeholder", robot="pepper"), "sim")
    try:
        harness.connect()
        harness.request(op="hello", id=1)
        harness.server.on_touch("touch_Platform_FrontRight_Bumper")
        assert harness.caller is not None
        harness.caller.settimeout(5)
        assert protocol.read_message(harness.caller)[0] == {
            "event": "touch",
            "sensor": "Bumper/FrontRight",
            "zone": "touch_Platform_FrontRight_Bumper",
        }
    finally:
        harness.close()


def test_a_touch_before_the_caller_connects_is_dropped(world: mujoco.MjModel):
    harness = Harness(world, "sim")
    try:
        harness.server.on_touch(
            "touch_Head_Front"
        )  # no connection yet: nothing to write to
        harness.connect()
        header, _ = harness.request(op="hello", id=1)
        assert header["id"] == 1  # the first message the caller gets is its answer
    finally:
        harness.close()


# --- the robot's screen (screen.md) ------------------------------------------------------------


@pytest.fixture
def pepper_world() -> mujoco.MjModel:
    return load_world("empty", "placeholder", robot="pepper", props=True)


def test_a_picture_sent_is_painted_on_the_peppers_screen(pepper_world: mujoco.MjModel):
    """The `screen` op takes an RGB picture as its payload; the window's next frame paints it."""
    screen = Screen.find(pepper_world)
    assert screen is not None
    harness = Harness(pepper_world, "sim", screen=screen)
    harness.connect()
    try:
        picture = np.zeros((800, 1280, 3), np.uint8)
        picture[:, 640:] = (0, 200, 0)
        header, _ = harness.request(
            picture.tobytes(), op="screen", id=1, shape=[800, 1280, 3]
        )
        assert header == {"id": 1, "ok": True, "shown": True}
        assert screen.paint()  # what the window does at its next frame
        start = int(pepper_world.tex_adr[screen.texture_id])
        texture = pepper_world.tex_data[start : start + 640 * 400 * 3].reshape(
            400, 640, 3
        )
        assert texture[200, 100].tolist() == [0, 0, 0]
        assert texture[200, 500].tolist() == [0, 200, 0]
        # a picture whose bytes do not match its shape is refused
        header, _ = harness.request(b"xx", op="screen", id=2, shape=[800, 1280, 3])
        assert header["ok"] is False and "bad screen picture" in header["error"]
    finally:
        harness.close()


def test_a_viewer_without_a_screen_takes_the_picture_and_shows_nothing(
    world: mujoco.MjModel,
):
    """A NAO, or a headless viewer: no screen to paint, the picture is dropped (`shown` false),
    in either mode."""
    harness = Harness(world, "sim")
    harness.connect()
    try:
        header, _ = harness.request(bytes(12), op="screen", id=1, shape=[2, 2, 3])
        assert header == {"id": 1, "ok": True, "shown": False}
    finally:
        harness.close()
    mirror = Harness(world, "mirror")
    mirror.connect()
    try:
        header, _ = mirror.request(bytes(12), op="screen", id=1, shape=[2, 2, 3])
        assert header == {"id": 1, "ok": True, "shown": False}
    finally:
        mirror.close()


def test_a_real_peppers_tablet_in_the_window_shows_the_callers_picture(
    pepper_world: mujoco.MjModel,
):
    """Mirror mode: a client of a real robot paints its own picture on its tablet (screen.md)."""
    screen = Screen.find(pepper_world)
    assert screen is not None
    mirror = Harness(pepper_world, "mirror", screen=screen)
    mirror.connect()
    try:
        picture = np.full((400, 640, 3), (0, 0, 200), np.uint8)
        header, _ = mirror.request(
            picture.tobytes(), op="screen", id=1, shape=[400, 640, 3]
        )
        assert header == {"id": 1, "ok": True, "shown": True}
        assert screen.paint()
    finally:
        mirror.close()
