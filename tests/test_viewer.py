import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field

import mujoco
import numpy as np
import pytest

from naoqi_viewer import NaoqiViewerConfig, client
from naoqi_viewer.cameras import CameraImage
from naoqi_viewer.meshes import ShellPainter
from naoqi_viewer.model import NaoPose, load_world
from naoqi_viewer.people import (
    PEOPLE_STALE_AFTER,
    PERSON_HIDDEN_RGBA,
    PERSON_RADIUS,
    PERSON_VISIBLE_RGBA,
    People,
    Person,
)
from naoqi_viewer.source import Sample, TargetInfo
from naoqi_viewer.viewer import (
    ATTRIBUTION,
    KEY_TOGGLE_CAMERAS,
    KEY_TOGGLE_MIRROR,
    KEY_TOGGLE_STATUS,
    KEY_TOGGLE_TRACKING,
    TOUCH_FLASH,
    TOUCH_FLASH_RGBA,
    ViewerState,
    attribution,
    run_headless,
)

VIEW = (0, 0, 1600, 1000)

UPRIGHT = ((0.0, 0.0, 0.3332), (1.0, 0.0, 0.0, 0.0))
RIGHT_ARM_BODIES = {"RShoulder", "RBicep", "RElbow", "RForeArm", "r_wrist"}


@dataclass
class FakeSource:
    """A PoseSource whose samples and target the test sets directly."""

    info: TargetInfo | None = None
    sample: Sample | None = None
    samples_per_second: float = 0.0
    seq: int = field(default=0)

    def latest(self) -> Sample | None:
        return self.sample

    def rate(self) -> float:
        return self.samples_per_second

    def close(self) -> None:
        pass

    def push(
        self,
        angles: dict[str, float],
        commanded: dict[str, float] | None = None,
        age: float = 0.0,
    ) -> Sample:
        self.seq += 1
        pose = NaoPose(angles, *UPRIGHT)
        self.sample = Sample(
            self.seq,
            pose,
            None if commanded is None else NaoPose(commanded, *UPRIGHT),
            time.monotonic() - age,
        )
        return self.sample


@dataclass
class FakeCameras:
    """An ImageSource whose images the test sets directly."""

    images: dict[str, CameraImage] = field(default_factory=dict)
    seq: int = 0

    def latest(self, camera: str) -> CameraImage | None:
        return self.images.get(camera)

    def rate(self) -> float:
        return 10.0

    def close(self) -> None:
        pass

    def push(self, camera: str, blue: int, age: float = 0.0) -> CameraImage:
        self.seq += 1
        image = np.zeros((240, 320, 3), dtype=np.uint8)
        image[..., 2] = blue
        self.images[camera] = CameraImage(
            camera,  # type: ignore[arg-type]
            image,
            self.seq,
            time.monotonic() - age,
            None,
        )
        return self.images[camera]


@pytest.fixture(scope="module")
def world() -> mujoco.MjModel:
    return load_world(variant="placeholder")


def joint(state: ViewerState, name: str) -> float:
    return float(state.data.qpos[state.model.jnt_qposadr[state.model.joint(name).id]])


def status(state: ViewerState) -> tuple[str, str] | None:
    for _, gridpos, left, right in state.texts(time.monotonic()):
        if gridpos == mujoco.mjtGridPos.mjGRID_TOPLEFT:
            return left or "", right or ""
    return None


def status_lines(state: ViewerState) -> tuple[str, str]:
    lines = status(state)
    assert lines is not None
    return lines


def test_update_poses_the_model_from_new_samples_only(world: mujoco.MjModel):
    source = FakeSource()
    state = ViewerState(world, source)
    assert state.update() is None

    first = source.push({"HeadYaw": 0.6})
    assert state.update() is first
    assert state.sample is first
    assert joint(state, "HeadYaw") == pytest.approx(0.6)

    state.data.qpos[world.jnt_qposadr[world.joint("HeadYaw").id]] = 0.0
    assert state.update() is None  # same seq: the pose is not written again
    assert joint(state, "HeadYaw") == 0.0

    source.push({"HeadYaw": -0.2})
    state.update()
    assert joint(state, "HeadYaw") == pytest.approx(-0.2)


def test_status_overlay_lines(world: mujoco.MjModel):
    source = FakeSource()
    state = ViewerState(world, source)
    assert status(state) == ("connecting\ndata age", "\nNO DATA")

    source.info = TargetInfo("tcp://127.0.0.1:9559", "naoqi-sim", "0.3.0")
    source.samples_per_second = 49.6
    source.push({}, age=0.04)
    left, right = status_lines(state)
    assert left.splitlines() == ["naoqi-sim", "NAOqi", "robot", "rate", "data age"]
    url, version, robot, rate, age = right.splitlines()
    assert (url, version, robot, rate) == (
        "tcp://127.0.0.1:9559",
        "0.3.0",
        "unknown",
        "50 Hz",
    )
    assert age.endswith(" ms") and 40 <= int(age.removesuffix(" ms")) < 500


def test_status_reads_stale_after_half_a_second_and_unknown_version(
    world: mujoco.MjModel,
):
    source = FakeSource(info=TargetInfo("tcp://nao.local:9559", "virtual", None))
    state = ViewerState(world, source)
    source.push({}, age=0.6)
    _, right = status_lines(state)
    assert right.splitlines()[1] == "unknown"
    assert right.splitlines()[4] == "STALE"


@pytest.mark.parametrize(
    ("robot_type", "robot_version", "robot_color", "line"),
    [
        ("Nao", "5.0.0", "RedP185C", "NAO V5 · RedP185C"),
        ("Nao", "6.0.0", None, "NAO V6"),
        (None, None, "Orange021C", "Orange021C"),
        (None, None, None, "unknown"),
    ],
)
def test_status_names_the_robot(
    world: mujoco.MjModel,
    robot_type: str | None,
    robot_version: str | None,
    robot_color: str | None,
    line: str,
):
    info = TargetInfo(
        "tcp://nao.local:9559",
        "real",
        "2.1.4.13",
        robot_type=robot_type,
        robot_version=robot_version,
        robot_color=robot_color,
    )
    state = ViewerState(world, FakeSource(info=info))
    left, right = status_lines(state)
    assert left.splitlines()[2] == "robot"
    assert right.splitlines()[2] == line


def test_a_robot_other_than_the_one_drawn_is_said(world: mujoco.MjModel):
    # The window draws a NAO; NAOqi now names a Pepper (a robot switched at the same address).
    source = FakeSource(
        info=TargetInfo(
            "tcp://robot.local:9559", "real", "2.5.10.7", "Juliette", "1.1.0"
        )
    )
    state = ViewerState(world, source, robot="nao")
    left, right = status_lines(state)
    assert left.splitlines()[3] == "connected to a Pepper"
    assert right.splitlines()[3] == "this window draws a NAO, reopen the viewer"
    assert right.splitlines()[2] == "Pepper (body 1.1.0)"

    # The robot drawn: no such line; nor for a type naoqi-viewer doesn't draw.
    for robot_type in ("Nao", None, "Romeo"):
        source.info = TargetInfo(
            "tcp://robot.local:9559", "real", "2.1.4.13", robot_type, "5.0.0"
        )
        left, _ = status_lines(state)
        assert not any(line.startswith("connected to") for line in left.splitlines())


def test_the_attribution_names_the_robot_drawn():
    assert (
        attribution("nao") == ATTRIBUTION == "NAO meshes © Aldebaran, CC BY-NC-ND 4.0"
    )
    assert attribution("pepper") == "Pepper meshes © Aldebaran, CC BY-NC-ND 4.0"


def test_the_shell_colour_follows_the_robot(world: mujoco.MjModel):
    # A painter over the floor's checker texture stands in for the atlas (test_meshes.py
    # tests the painter on one); this tests when ViewerState paints.
    checker = mujoco.mj_name2id(world, mujoco.mjtObj.mjOBJ_TEXTURE, "checker")
    part = np.zeros((world.tex_height[checker], world.tex_width[checker]), dtype=bool)
    part[0, 0] = True
    painter = ShellPainter(world, {checker: (part, ~part)})
    source = FakeSource()
    state = ViewerState(world, source, shell=painter)

    state.update()
    assert painter.color == "light-grey"  # no robot yet
    assert state.take_repainted() == (checker,)
    state.update()
    assert state.take_repainted() == ()  # unchanged: nothing to upload

    source.info = TargetInfo(
        "tcp://nao.local:9559", "real", "2.1.4.13", "Nao", "5.0.0", "RedP185C"
    )
    state.update()
    assert painter.color == "red"
    assert state.take_repainted() == (checker,)

    # A reconnection to another robot, which names no colour: its version's.
    source.info = TargetInfo(
        "tcp://nao.local:9559", "naoqi-sim", "2.8.7.4", "Nao", "6.0.0"
    )
    state.update()
    assert painter.color == "grey"
    assert state.take_repainted() == (checker,)


def test_f9_toggles_the_status_overlay_and_letters_do_not(world: mujoco.MjModel):
    state = ViewerState(world, FakeSource())
    state.on_key(ord("O"))
    assert status(state) is not None
    state.on_key(KEY_TOGGLE_STATUS)
    assert status(state) is None
    state.on_key(KEY_TOGGLE_STATUS)
    assert status(state) is not None


def push_torso_at(source: FakeSource, x: float, y: float) -> None:
    source.seq += 1
    pose = NaoPose({}, (x, y, UPRIGHT[0][2]), UPRIGHT[1])
    source.sample = Sample(source.seq, pose, None, time.monotonic())


def torso(state: ViewerState) -> list[float]:
    return [float(v) for v in state.data.xpos[state.model.body("torso").id]]


def test_window_camera_starts_free_facing_the_torso(world: mujoco.MjModel):
    state = ViewerState(world, FakeSource())
    cam = mujoco.MjvCamera()
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_FREE
    assert (cam.azimuth, cam.elevation, cam.distance) == (150.0, -15.0, 1.3)
    assert (
        torso(state)[2] > 0.1
    )  # the unposed model stands: the torso is not at the origin
    assert list(cam.lookat) == pytest.approx(torso(state))


def test_window_camera_meets_the_first_sample_then_is_the_watchers(
    world: mujoco.MjModel,
):
    source = FakeSource()
    state = ViewerState(world, source)
    cam = mujoco.MjvCamera()
    state.aim_camera(cam)

    push_torso_at(source, 2.0, -1.0)
    state.update()
    state.aim_camera(cam)
    assert list(cam.lookat) == pytest.approx([2.0, -1.0, UPRIGHT[0][2]])

    # The watcher pans and turns; a robot that walks on does not take the camera back.
    cam.lookat[:] = (0.5, 0.5, 0.2)
    cam.azimuth = 40.0
    push_torso_at(source, 3.0, -1.0)
    state.update()
    state.aim_camera(cam)
    assert list(cam.lookat) == pytest.approx([0.5, 0.5, 0.2])
    assert cam.azimuth == 40.0


def test_f12_locks_the_camera_on_the_torso_and_frees_it(world: mujoco.MjModel):
    source = FakeSource()
    state = ViewerState(world, source)
    cam = mujoco.MjvCamera()
    state.aim_camera(cam)
    cam.azimuth, cam.distance = 70.0, 2.0  # the watcher's own view

    state.on_key(KEY_TOGGLE_TRACKING)
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING
    assert cam.trackbodyid == world.body("torso").id
    assert (cam.azimuth, cam.distance) == (70.0, 2.0)
    state.aim_camera(cam)  # one press, one switch
    assert cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING

    # Locked, MuJoCo follows the robot (its torso's subtree, the whole body) as it walks.
    push_torso_at(source, 1.5, 0.5)
    state.update()
    scene = mujoco.MjvScene(world, maxgeom=1000)
    mujoco.mjv_updateScene(
        world,
        state.data,
        mujoco.MjvOption(),
        None,
        cam,
        mujoco.mjtCatBit.mjCAT_ALL,
        scene,
    )
    robot = [float(v) for v in state.data.subtree_com[world.body("torso").id]]
    assert robot[:2] == pytest.approx([1.5, 0.5], abs=0.05)
    assert list(cam.lookat) == pytest.approx(robot)

    state.on_key(KEY_TOGGLE_TRACKING)
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_FREE
    assert list(cam.lookat) == pytest.approx(robot)  # freed where it was

    # After MuJoCo's Esc (free) F12 locks; while MuJoCo tracks another body, F12 frees.
    state.on_key(KEY_TOGGLE_TRACKING)
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE  # Esc
    state.on_key(KEY_TOGGLE_TRACKING)
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = world.body("RForeArm").id
    state.on_key(KEY_TOGGLE_TRACKING)
    state.aim_camera(cam)
    assert cam.type == mujoco.mjtCamera.mjCAMERA_FREE


def test_attribution_only_when_given(world: mujoco.MjModel):
    def bottom_right(state: ViewerState) -> list[str]:
        texts = state.texts(time.monotonic())
        return [
            left or ""
            for _, pos, left, _ in texts
            if pos == mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT
        ]

    assert bottom_right(ViewerState(world, FakeSource())) == []
    with_meshes = ViewerState(world, FakeSource(), attribution=ATTRIBUTION)
    with_meshes.on_key(KEY_TOGGLE_STATUS)
    assert bottom_right(with_meshes) == [ATTRIBUTION]


def test_camera_pictures_fill_both_slots_top_camera_first(world: mujoco.MjModel):
    cameras = FakeCameras()
    state = ViewerState(world, FakeSource(), cameras=cameras)
    pictures = state.pictures(VIEW)
    assert pictures is not None and len(pictures) == 2
    (top_rect, top), (bottom_rect, bottom) = pictures
    assert top_rect[1] > bottom_rect[1]  # the top camera's picture is the higher one
    assert top.shape == (top_rect[3], top_rect[2], 3) == (300, 400, 3)
    assert top[150, 200].tolist() == [40, 40, 40]  # a placeholder before any image
    assert top[0, 0].tolist() == [220, 220, 220]  # framed

    cameras.push("top", 7)
    pictures = state.pictures(VIEW)
    assert pictures is not None
    (_, top), (_, bottom) = pictures
    assert top[150, 200].tolist() == [0, 0, 7] and top[0, 0].tolist() == [220, 220, 220]
    assert bottom[150, 200].tolist() == [40, 40, 40]  # still waiting

    assert state.pictures((0, 0, 100, 80)) is None  # too small a view


def test_pictures_change_on_new_images_resizes_and_f10_only(world: mujoco.MjModel):
    cameras = FakeCameras()
    state = ViewerState(world, FakeSource(), cameras=cameras)
    assert state.pictures_changed(VIEW)  # the first draw
    assert not state.pictures_changed(VIEW)
    cameras.push("bottom", 1)
    assert state.pictures_changed(VIEW) and not state.pictures_changed(VIEW)
    assert state.pictures_changed((0, 0, 1200, 800))  # resized
    state.on_key(KEY_TOGGLE_CAMERAS)
    assert state.pictures_changed((0, 0, 1200, 800))
    assert state.pictures((0, 0, 1200, 800)) is None  # hidden
    state.on_key(KEY_TOGGLE_CAMERAS)
    assert state.pictures_changed((0, 0, 1200, 800))
    assert state.pictures((0, 0, 1200, 800)) is not None

    plain = ViewerState(world, FakeSource())
    assert plain.pictures(VIEW) is None and not plain.pictures_changed(VIEW)
    plain.on_key(KEY_TOGGLE_CAMERAS)  # harmless without cameras
    assert not plain.pictures_changed(VIEW)


def test_pictures_are_mirrored_unless_turned_off_and_f11_switches(
    world: mujoco.MjModel,
):
    cameras = FakeCameras()
    image = cameras.push("top", 0)
    image.image[:, :160] = (200, 0, 0)  # the left half red, as NAOqi serves it

    def top_picture(state: ViewerState) -> np.ndarray:
        pictures = state.pictures(VIEW)
        assert pictures is not None
        return pictures[0][1]

    def labels(state: ViewerState) -> list[str]:
        left, _ = status_lines(state)
        return left.splitlines()[-2:]

    red, black = [200, 0, 0], [0, 0, 0]
    mirrored = ViewerState(world, FakeSource(), cameras=cameras)
    picture = top_picture(mirrored)
    assert (picture[150, 50].tolist(), picture[150, 350].tolist()) == (black, red)
    assert labels(mirrored) == ["top camera (mirrored)", "bottom camera (mirrored)"]

    plain = ViewerState(world, FakeSource(), cameras=cameras, cameras_mirror=False)
    picture = top_picture(plain)
    assert (picture[150, 50].tolist(), picture[150, 350].tolist()) == (red, black)
    assert labels(plain) == ["top camera", "bottom camera"]

    assert mirrored.pictures_changed(VIEW) and not mirrored.pictures_changed(VIEW)
    mirrored.on_key(KEY_TOGGLE_MIRROR)
    assert mirrored.pictures_changed(VIEW)  # F11 asks for a redraw
    assert top_picture(mirrored)[150, 50].tolist() == red
    assert labels(mirrored) == ["top camera", "bottom camera"]
    assert image.image[0, 0].tolist() == red  # the source's image is never flipped


def test_camera_status_lines(world: mujoco.MjModel):
    cameras = FakeCameras()
    source = FakeSource(info=TargetInfo("tcp://nao.local:9559", "real", "2.1.4.13"))
    state = ViewerState(world, source, cameras=cameras)
    source.push({})
    left, right = status_lines(state)
    assert left.splitlines()[-2:] == [
        "top camera (mirrored)",
        "bottom camera (mirrored)",
    ]
    assert right.splitlines()[-2:] == ["NO IMAGE", "NO IMAGE"]

    cameras.push("top", 1, age=0.08)
    cameras.push("bottom", 2, age=1.2)
    _, right = status_lines(state)
    top, bottom = right.splitlines()[-2:]
    assert top.endswith(" ms") and 80 <= int(top.removesuffix(" ms")) < 1000
    assert bottom == "STALE"

    before_connection = ViewerState(world, FakeSource(), cameras=cameras)
    left, _ = status_lines(before_connection)
    assert left.splitlines() == [
        "connecting",
        "data age",
        "top camera (mirrored)",
        "bottom camera (mirrored)",
    ]

    state.on_key(KEY_TOGGLE_STATUS)
    assert status(state) is None  # F9 hides the camera lines with the rest


def visible_ghost_bodies(state: ViewerState, scene: mujoco.MjvScene) -> set[str]:
    state.draw_ghost(scene)
    bodies = set()
    for i in range(scene.ngeom):
        geom = scene.geoms[i]
        assert (
            state.model.geom_group[geom.objid] == 1
        )  # robot visuals only, never the floor
        if geom.rgba[3] > 0:
            bodies.add(state.model.body(state.model.geom_bodyid[geom.objid]).name)
    return bodies


def test_ghost_shows_only_the_bodies_off_their_commanded_pose(world: mujoco.MjModel):
    source = FakeSource()
    state = ViewerState(world, source, ghost=True)
    scene = mujoco.MjvScene(world, maxgeom=2000)

    source.push({"RShoulderPitch": -0.5}, commanded={"RShoulderPitch": -1.3})
    state.update()
    ghost = visible_ghost_bodies(state, scene)
    assert RIGHT_ARM_BODIES <= ghost
    assert not {"torso", "Head", "LBicep", "l_ankle"} & ghost

    source.push({"RShoulderPitch": -1.3}, commanded={"RShoulderPitch": -1.3})
    state.update()
    assert visible_ghost_bodies(state, scene) == set()


def test_no_ghost_without_commanded_angles_or_when_disabled(world: mujoco.MjModel):
    scene = mujoco.MjvScene(world, maxgeom=2000)
    source = FakeSource()
    state = ViewerState(world, source, ghost=True)
    source.push({"HeadYaw": 0.3})
    state.update()
    state.draw_ghost(scene)
    assert scene.ngeom == 0

    plain = ViewerState(world, source)
    source.push({"HeadYaw": 0.3}, commanded={"HeadYaw": -0.3})
    plain.update()
    plain.draw_ghost(scene)
    assert scene.ngeom == 0


def test_run_headless_poses_the_model_each_frame_until_stopped(world: mujoco.MjModel):
    source = FakeSource()
    stop = threading.Event()
    frames: list[tuple[int, float]] = []
    pushed_second = threading.Event()

    def on_frame(model: mujoco.MjModel, data: mujoco.MjData, sample: Sample | None):
        yaw = float(data.qpos[model.joint("HeadYaw").qposadr[0]])
        frames.append((sample.seq if sample is not None else 0, yaw))
        if len(frames) == 3:
            source.push({"HeadYaw": 0.4})
        if len(frames) == 6:
            source.push({"HeadYaw": -0.2})
            pushed_second.set()
        if len(frames) >= 9:
            stop.set()

    loop = threading.Thread(
        target=run_headless,
        args=(world, source),
        kwargs={"on_frame": on_frame, "stop": stop},
    )
    started = time.monotonic()
    loop.start()
    loop.join(timeout=5)
    assert not loop.is_alive(), "run_headless did not return once stopped"
    assert pushed_second.is_set()
    assert frames[0] == (0, 0.0)  # no pose yet
    assert frames[3] == (1, pytest.approx(0.4)) and frames[6] == (
        2,
        pytest.approx(-0.2),
    )
    assert time.monotonic() - started >= 8 / 60 * 0.9  # paced at the frame rate


@pytest.mark.skipif(
    sys.platform == "win32",
    reason="MuJoCo renders offscreen on Windows through GLFW itself, in a hidden window",
)
def test_a_headless_viewer_process_does_not_load_the_window_stack():
    # With the environment launch() gives a headless viewer: on Linux, MuJoCo's default
    # backend is GLFW itself, which MUJOCO_GL=egl replaces.
    headless = NaoqiViewerConfig(mode="sim", headless=True)
    code = "import sys, naoqi_viewer.viewer_process; print(sorted(m for m in ('glfw', 'mujoco.viewer') if m in sys.modules))"
    result = subprocess.run(
        [sys.executable, "-c", code],
        env=client._viewer_env(headless),
        capture_output=True,
        text=True,
        check=True,
    )
    assert result.stdout.strip() == "[]"


@dataclass
class FakePeople:
    people: People | None = None

    def latest(self) -> People | None:
        return self.people

    def rate(self) -> float:
        return 10.0

    def close(self) -> None:
        pass


def test_people_markers_are_drawn_after_the_ghost_with_labels_and_colours(
    world: mujoco.MjModel,
):
    people = FakePeople()
    state = ViewerState(world, FakeSource(), people=people)
    scene = mujoco.MjvScene(world, maxgeom=50)
    state.draw_ghost(scene)
    state.draw_people(scene, time.monotonic())
    assert scene.ngeom == 0  # no answer yet
    now = time.monotonic()
    people.people = People(
        (Person(7, (1.0, 0.5, 1.6), True), Person(8, (2.0, -1.0, 1.5), False)), 1, now
    )
    state.draw_people(scene, now)
    assert scene.ngeom == 2
    first, second = scene.geoms[0], scene.geoms[1]
    assert first.type == mujoco.mjtGeom.mjGEOM_SPHERE
    assert tuple(first.pos) == pytest.approx((1.0, 0.5, 1.6))
    assert first.size[0] == pytest.approx(PERSON_RADIUS)
    assert tuple(first.rgba) == pytest.approx(PERSON_VISIBLE_RGBA)
    assert tuple(second.rgba) == pytest.approx(PERSON_HIDDEN_RGBA)
    assert (first.label, second.label) == ("7", "8")
    scene.ngeom = 0
    state.draw_people(scene, now + PEOPLE_STALE_AFTER + 0.1)
    assert scene.ngeom == 0  # stale


def test_no_people_source_draws_nothing_and_adds_no_status_line(world: mujoco.MjModel):
    state = ViewerState(world, FakeSource())
    scene = mujoco.MjvScene(world, maxgeom=10)
    state.draw_people(scene, time.monotonic())
    assert scene.ngeom == 0
    assert "people" not in status_lines(state)[0].splitlines()


def test_the_people_status_line(world: mujoco.MjModel):
    people = FakePeople()
    state = ViewerState(world, FakeSource(), people=people)
    left, right = status_lines(state)
    assert (left.splitlines()[-1], right.splitlines()[-1]) == ("people", "NO DATA")
    people.people = People((Person(1, (1, 0, 1.6), True),), 1, time.monotonic())
    assert status_lines(state)[1].splitlines()[-1] == "1 (1 visible)"


def double_click(
    state: ViewerState, perturb: mujoco.MjvPerturb, body: str, world_point: np.ndarray
) -> None:
    """Set the perturbation as MuJoCo's double-click does: the body, and the point in its frame."""
    body_id = state.model.body(body).id
    perturb.select = body_id
    perturb.localpos[:] = state.data.xmat[body_id].reshape(3, 3).T @ (
        world_point - state.data.xpos[body_id]
    )


def zone_centre(state: ViewerState, zone: str) -> np.ndarray:
    return state.data.geom_xpos[state.model.geom(zone).id].copy()


@pytest.fixture
def posed(world: mujoco.MjModel) -> ViewerState:
    source = FakeSource()
    state = ViewerState(world, source)
    source.push({"HeadYaw": 0.3, "LShoulderPitch": 0.4})
    state.update()
    return state


@pytest.mark.parametrize(
    ("zone", "body"),
    [
        ("touch_Head_Front", "Head"),
        ("touch_Head_Rear", "Head"),
        ("touch_LHand_Back", "l_wrist"),
        ("touch_RHand_Left", "r_wrist"),
        ("touch_LFoot_Bumper_Right", "l_ankle"),
    ],
)
def test_a_double_click_on_a_zone_is_one_touch_and_clears_the_selection(
    posed: ViewerState, zone: str, body: str
):
    perturb = mujoco.MjvPerturb()
    double_click(posed, perturb, body, zone_centre(posed, zone))
    assert posed.take_touch(perturb, time.monotonic()) == zone
    assert perturb.select == 0
    # Nothing more until the next double-click, which is a second touch of the same zone.
    assert posed.take_touch(perturb, time.monotonic()) is None
    double_click(posed, perturb, body, zone_centre(posed, zone))
    assert posed.take_touch(perturb, time.monotonic()) == zone


@pytest.mark.parametrize(
    ("zone", "body"),
    [
        ("touch_Head_Middle", "Head"),
        ("touch_RHand_Back", "r_wrist"),
        ("touch_Platform_FrontLeft_Bumper", "Tibia"),
        ("touch_Platform_Back_Bumper", "Tibia"),
    ],
)
def test_a_double_click_on_a_peppers_zone_is_a_touch(zone: str, body: str):
    source = FakeSource()
    state = ViewerState(load_world(variant="placeholder", robot="pepper"), source)
    source.push({"HeadYaw": 0.3, "HipPitch": -0.2})
    state.update()
    perturb = mujoco.MjvPerturb()
    double_click(state, perturb, body, zone_centre(state, zone))
    assert state.take_touch(perturb, time.monotonic()) == zone


def test_a_double_click_off_the_zones_is_no_touch_and_keeps_the_selection(
    posed: ViewerState,
):
    perturb = mujoco.MjvPerturb()
    # The arm, where no sensor is.
    double_click(
        posed, perturb, "LBicep", posed.data.xpos[posed.model.body("LBicep").id]
    )
    assert posed.take_touch(perturb, time.monotonic()) is None
    assert perturb.select == posed.model.body("LBicep").id
    # Then a zone on another body: a new selection, so a touch.
    double_click(posed, perturb, "Head", zone_centre(posed, "touch_Head_Middle"))
    assert posed.take_touch(perturb, time.monotonic()) == "touch_Head_Middle"
    # The floor (the world body) selects nothing.
    perturb.select = 0
    assert posed.take_touch(perturb, time.monotonic()) is None


def test_a_double_click_on_a_prop_is_no_touch():
    world = load_world(variant="placeholder", props=True)
    source = FakeSource()
    state = ViewerState(world, source)
    source.push({})
    state.update()
    perturb = mujoco.MjvPerturb()
    prop = world.body("face_1").id
    perturb.select = prop
    assert state.take_touch(perturb, time.monotonic()) is None
    assert perturb.select == prop


def test_the_touched_zone_flashes_for_its_time_only(posed: ViewerState):
    scene = mujoco.MjvScene(posed.model, maxgeom=50)
    now = time.monotonic()
    posed.draw_touch_flash(scene, now)
    assert scene.ngeom == 0  # nothing touched yet
    perturb = mujoco.MjvPerturb()
    double_click(posed, perturb, "Head", zone_centre(posed, "touch_Head_Front"))
    posed.take_touch(perturb, now)

    posed.draw_touch_flash(scene, now + TOUCH_FLASH / 2)
    assert scene.ngeom == 1
    geom = scene.geoms[0]
    zone = posed.model.geom("touch_Head_Front").id
    assert geom.type == posed.model.geom_type[zone]
    assert np.allclose(geom.pos, posed.data.geom_xpos[zone])
    assert np.allclose(geom.size, posed.model.geom_size[zone])
    assert np.allclose(geom.rgba, TOUCH_FLASH_RGBA)

    scene.ngeom = 0
    posed.draw_touch_flash(scene, now + TOUCH_FLASH + 0.01)
    assert scene.ngeom == 0
