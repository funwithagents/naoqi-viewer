import io
import logging
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pytest
from mesh_archive import install_fake_release

from naoqi_viewer import meshes
from naoqi_viewer import model as nao_model
from naoqi_viewer.config import Robot
from naoqi_viewer.model import (
    JOINT_NAMES,
    PEPPER_JOINT_NAMES,
    ROBOTS,
    TOUCH_MARGIN,
    TOUCH_SENSORS,
    TOUCH_ZONES,
    NaoPose,
    PoseWriter,
    load_world,
    resolve_variant,
    robot_for_type,
    touch_zone_at,
)

_REPO_ROOT = Path(__file__).resolve().parent.parent
_URDF = _REPO_ROOT / "third_party" / "nao_description" / "nao.urdf"
_PEPPER_URDF = _REPO_ROOT / "third_party" / "pepper_description" / "pepper.urdf"
_NAO_XML = Path(nao_model.__file__).parent / "models" / "nao.xml"
_TWO_YES = "yes\nyes\n"

# nao.xml site or camera -> the URDF link whose frame it reproduces.
_SITE_FRAMES = {
    "Head": "Head",
    "LArm": "l_gripper",
    "RArm": "r_gripper",
    "LLeg": "l_sole",
    "RLeg": "r_sole",
    "imu": "ImuTorsoAccelerometer_frame",
    **{
        f"{s}Fsr{c}": f"{s}Fsr{c}_frame" for s in "LR" for c in ("FL", "FR", "RL", "RR")
    },
}
_CAMERA_FRAMES = {"CameraTop": "CameraTop_frame", "CameraBottom": "CameraBottom_frame"}
# Where nao.xml deliberately departs from the URDF (specs/model.md, Effector sites): site ->
# offset from the URDF frame, in that frame. The URDF's r_gripper z (-0.01213) breaks the arms'
# symmetry; NAOqi's RArm sits at l_gripper's -0.01231, as check-model measured.
_URDF_CORRECTIONS = {"RArm": np.array([0.0, 0.0, -0.00018])}


def _load_urdf(path: Path) -> mujoco.MjModel:
    """A vendored URDF as MuJoCo loads it, frames kept, meshes stripped: the kinematic reference."""
    root = ET.parse(path).getroot()
    for link in root.findall("link"):
        for tag in ("visual", "collision"):
            for element in link.findall(tag):
                link.remove(element)
    mujoco_ext = ET.SubElement(root, "mujoco")
    ET.SubElement(mujoco_ext, "compiler", fusestatic="false", discardvisual="false")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


@pytest.fixture(scope="module")
def urdf_model() -> mujoco.MjModel:
    return _load_urdf(_URDF)


@pytest.fixture(scope="module")
def world() -> mujoco.MjModel:
    return load_world(variant="placeholder")


@pytest.fixture(scope="module", params=["nao", "pepper"])
def any_world(request: pytest.FixtureRequest) -> tuple[Robot, mujoco.MjModel]:
    """Each robot's placeholder model, for the tests that hold for both."""
    robot: Robot = request.param
    return robot, load_world(variant="placeholder", robot=robot)


def _hinge_names(model: mujoco.MjModel) -> list[str]:
    return [
        model.joint(j).name
        for j in range(model.njnt)
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
    ]


def _standing(angles: dict[str, float]) -> NaoPose:
    """A pose with the torso upright at the origin, 30 cm up."""
    return NaoPose(angles, (0.0, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0))


def _relative_to(
    data: mujoco.MjData, origin_body: int, pos: np.ndarray, mat: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    rot = data.xmat[origin_body].reshape(3, 3)
    return rot.T @ (pos - data.xpos[origin_body]), rot.T @ mat.reshape(3, 3)


def test_body_joints_match_the_urdf_names_axes_and_ranges(
    world: mujoco.MjModel, urdf_model: mujoco.MjModel
):
    assert len(JOINT_NAMES) == 26
    assert set(_hinge_names(world)) == set(_hinge_names(urdf_model))
    for name in JOINT_NAMES:
        ours, theirs = world.joint(name), urdf_model.joint(name)
        np.testing.assert_allclose(ours.range, theirs.range, atol=1e-5, err_msg=name)


def test_forward_kinematics_match_the_urdf(
    world: mujoco.MjModel, urdf_model: mujoco.MjModel
):
    ours, theirs = mujoco.MjData(world), mujoco.MjData(urdf_model)
    rng = np.random.default_rng(7)
    torso_ours, torso_theirs = world.body("torso").id, urdf_model.body("torso").id
    for _ in range(20):
        # Any configuration, fingers included: this checks frames, not couplings.
        for name in _hinge_names(world):
            lo, hi = (
                world.joint(name).range
                if world.jnt_limited[world.joint(name).id]
                else (-1.0, 1.0)
            )
            value = rng.uniform(lo, hi)
            ours.qpos[world.jnt_qposadr[world.joint(name).id]] = value
            theirs.qpos[urdf_model.jnt_qposadr[urdf_model.joint(name).id]] = value
        # LArm/RArm sit at the gripper offset on the wrist: compare them with LHand/RHand at 0.
        for hand in ("LHand", "RHand"):
            ours.qpos[world.jnt_qposadr[world.joint(hand).id]] = 0.0
            theirs.qpos[urdf_model.jnt_qposadr[urdf_model.joint(hand).id]] = 0.0
        mujoco.mj_kinematics(world, ours)
        mujoco.mj_camlight(world, ours)
        mujoco.mj_kinematics(urdf_model, theirs)

        for b in range(world.nbody):
            name = world.body(b).name
            if name in ("world", "torso"):
                continue
            pos_o, rot_o = _relative_to(ours, torso_ours, ours.xpos[b], ours.xmat[b])
            pos_t, rot_t = _relative_to(
                theirs,
                torso_theirs,
                theirs.xpos[urdf_model.body(name).id],
                theirs.xmat[urdf_model.body(name).id],
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=name)
            np.testing.assert_allclose(rot_o, rot_t, atol=1e-5, err_msg=name)

        for site, frame in _SITE_FRAMES.items():
            frame_id = urdf_model.body(frame).id
            pos_o, _ = _relative_to(
                ours, torso_ours, ours.site(site).xpos, ours.site(site).xmat
            )
            frame_pos = theirs.xpos[frame_id] + theirs.xmat[frame_id].reshape(
                3, 3
            ) @ _URDF_CORRECTIONS.get(site, np.zeros(3))
            pos_t, _ = _relative_to(
                theirs, torso_theirs, frame_pos, theirs.xmat[frame_id]
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=site)

        for camera, frame in _CAMERA_FRAMES.items():
            frame_id = urdf_model.body(frame).id
            pos_o, rot_o = _relative_to(
                ours, torso_ours, ours.cam(camera).xpos, ours.cam(camera).xmat
            )
            pos_t, rot_t = _relative_to(
                theirs, torso_theirs, theirs.xpos[frame_id], theirs.xmat[frame_id]
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=camera)
            # MuJoCo cameras look along -Z with +Y up; the URDF camera frame looks along +X with +Z up.
            np.testing.assert_allclose(
                -rot_o[:, 2], rot_t[:, 0], atol=1e-5, err_msg=camera
            )
            np.testing.assert_allclose(
                rot_o[:, 1], rot_t[:, 2], atol=1e-5, err_msg=camera
            )


# --- The Pepper against its URDF ------------------------------------------------------

# pepper.xml site or camera -> the URDF link whose frame it reproduces, and its offset from that
# frame where pepper.xml deliberately departs from the URDF (specs/model.md, The Pepper):
# NAOqi's LArm/RArm and Leg effectors, measured on naoqi-sim's Pepper.
_PEPPER_SITE_FRAMES = {
    "Head": ("Head", np.zeros(3)),
    "LArm": ("l_gripper", np.array([0.0445, 0.0, -0.0303])),
    "RArm": ("r_gripper", np.array([0.0445, 0.0, -0.0303])),
    "Leg": ("base_footprint", np.array([0.0062, 0.0, 0.0])),
    "imu": ("ImuTorsoAccelerometer_frame", np.zeros(3)),
}
# pepper.xml's HeadPitch stops where NAOqi's does, not at the URDF's 0.637045.
_PEPPER_RANGES = {"HeadPitch": (-0.706858, 0.4451)}


@pytest.fixture(scope="module")
def pepper() -> mujoco.MjModel:
    return load_world(variant="placeholder", robot="pepper")


@pytest.fixture(scope="module")
def pepper_urdf() -> mujoco.MjModel:
    return _load_urdf(_PEPPER_URDF)


def test_pepper_joints_match_the_urdf_names_axes_and_ranges(
    pepper: mujoco.MjModel, pepper_urdf: mujoco.MjModel
):
    assert len(PEPPER_JOINT_NAMES) == 20
    assert set(_hinge_names(pepper)) == set(_hinge_names(pepper_urdf))
    for name in PEPPER_JOINT_NAMES:
        ours, theirs = pepper.joint(name), pepper_urdf.joint(name)
        np.testing.assert_allclose(ours.axis, theirs.axis, atol=1e-6, err_msg=name)
        if name.startswith("Wheel"):  # continuous: no range
            assert not pepper.jnt_limited[ours.id], name
            continue
        expected = _PEPPER_RANGES.get(name, tuple(theirs.range))
        np.testing.assert_allclose(ours.range, expected, atol=1e-5, err_msg=name)


def test_pepper_forward_kinematics_match_the_urdf(
    pepper: mujoco.MjModel, pepper_urdf: mujoco.MjModel
):
    ours, theirs = mujoco.MjData(pepper), mujoco.MjData(pepper_urdf)
    rng = np.random.default_rng(11)
    torso_ours, torso_theirs = pepper.body("torso").id, pepper_urdf.body("torso").id
    for _ in range(20):
        for name in _hinge_names(pepper):
            limited = pepper.jnt_limited[pepper.joint(name).id]
            lo, hi = pepper.joint(name).range if limited else (-1.0, 1.0)
            value = rng.uniform(lo, hi)
            ours.qpos[pepper.jnt_qposadr[pepper.joint(name).id]] = value
            theirs.qpos[pepper_urdf.jnt_qposadr[pepper_urdf.joint(name).id]] = value
        for hand in ("LHand", "RHand"):  # the gripper frames rotate with the hand joint
            ours.qpos[pepper.jnt_qposadr[pepper.joint(hand).id]] = 0.0
            theirs.qpos[pepper_urdf.jnt_qposadr[pepper_urdf.joint(hand).id]] = 0.0
        mujoco.mj_kinematics(pepper, ours)
        mujoco.mj_camlight(pepper, ours)
        mujoco.mj_kinematics(pepper_urdf, theirs)

        for b in range(pepper.nbody):
            name = pepper.body(b).name
            if name in ("world", "torso"):
                continue
            pos_o, rot_o = _relative_to(ours, torso_ours, ours.xpos[b], ours.xmat[b])
            body = pepper_urdf.body(name).id
            pos_t, rot_t = _relative_to(
                theirs, torso_theirs, theirs.xpos[body], theirs.xmat[body]
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=name)
            np.testing.assert_allclose(rot_o, rot_t, atol=1e-5, err_msg=name)

        for site, (frame, offset) in _PEPPER_SITE_FRAMES.items():
            frame_id = pepper_urdf.body(frame).id
            frame_pos = (
                theirs.xpos[frame_id] + theirs.xmat[frame_id].reshape(3, 3) @ offset
            )
            pos_o, _ = _relative_to(
                ours, torso_ours, ours.site(site).xpos, ours.site(site).xmat
            )
            pos_t, _ = _relative_to(
                theirs, torso_theirs, frame_pos, theirs.xmat[frame_id]
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=site)

        for camera in ("CameraTop", "CameraBottom"):
            frame_id = pepper_urdf.body(f"{camera}_frame").id
            pos_o, rot_o = _relative_to(
                ours, torso_ours, ours.cam(camera).xpos, ours.cam(camera).xmat
            )
            pos_t, rot_t = _relative_to(
                theirs, torso_theirs, theirs.xpos[frame_id], theirs.xmat[frame_id]
            )
            np.testing.assert_allclose(pos_o, pos_t, atol=1e-5, err_msg=camera)
            np.testing.assert_allclose(
                -rot_o[:, 2], rot_t[:, 0], atol=1e-5, err_msg=camera
            )
            np.testing.assert_allclose(
                rot_o[:, 1], rot_t[:, 2], atol=1e-5, err_msg=camera
            )


def test_pepper_cameras_have_naoqis_field_of_view(pepper: mujoco.MjModel):
    for camera in ("CameraTop", "CameraBottom"):
        assert pepper.cam(camera).fovy[0] == pytest.approx(44.3)


def test_pepper_fingers_follow_their_hand(pepper: mujoco.MjModel):
    data = mujoco.MjData(pepper)
    writer = PoseWriter(pepper)
    writer.apply(
        data, NaoPose({"LHand": 0.7, "RHand": 0.2}, (0, 0, 0.82), (1, 0, 0, 0))
    )
    for side, value in (("L", 0.7), ("R", 0.2)):
        for finger in (f"{side}Finger11", f"{side}Finger43", f"{side}Thumb2"):
            assert data.qpos[pepper.jnt_qposadr[pepper.joint(finger).id]] == (
                pytest.approx(0.872665 * value)
            )


def test_pepper_stands_on_the_floor_on_its_wheels(pepper: mujoco.MjModel):
    data = mujoco.MjData(pepper)
    PoseWriter(pepper).apply(data, NaoPose({}, (0, 0, 0.82), (1, 0, 0, 0)))
    assert data.site("Leg").xpos[2] == pytest.approx(0.0, abs=1e-6)
    for wheel in ("WheelFL_link", "WheelFR_link", "WheelB_link"):
        geom = next(
            g
            for g in range(pepper.ngeom)
            if pepper.geom_bodyid[g] == pepper.body(wheel).id
        )
        bottom = data.geom_xpos[geom][2] - pepper.geom_size[geom][0]
        assert bottom == pytest.approx(0.0, abs=1e-3), wheel


@pytest.mark.parametrize(
    ("robot_type", "robot"),
    [
        ("Nao", "nao"),
        ("nao", "nao"),
        ("Juliette", "pepper"),  # what a Pepper's NAOqi names its body
        (" juliette ", "pepper"),
        ("Pepper", "pepper"),
        ("Romeo", None),
        ("", None),
        (None, None),
    ],
)
def test_robot_for_type(robot_type: str | None, robot: str | None):
    assert robot_for_type(robot_type) == robot


def test_the_robots_tables_name_what_their_models_hold():
    for robot, entry in ROBOTS.items():
        model = load_world(variant="placeholder", robot=robot)
        for name in entry.joint_names:
            assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) >= 0, name
        for site in entry.effectors:
            assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site) >= 0, site
        spec = mujoco.MjSpec.from_file(str(entry.model_file))  # kept: its geoms need it
        assert any(g.classname.name == entry.visual_class for g in spec.geoms)
    assert ROBOTS["pepper"].view_distance > ROBOTS["nao"].view_distance


def test_opening_the_hand_does_not_move_the_arm_effector(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    writer = PoseWriter(world)
    writer.apply(data, _standing({"LHand": 0.0, "LWristYaw": 0.3}))
    before = (data.site("LArm").xpos.copy(), data.site("LArm").xmat.copy())
    writer.apply(data, _standing({"LHand": 1.0, "LWristYaw": 0.3}))
    np.testing.assert_allclose(data.site("LArm").xpos, before[0], atol=1e-12)
    np.testing.assert_allclose(data.site("LArm").xmat, before[1], atol=1e-12)


def test_pose_writer_writes_the_torso_pose_and_named_angles(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    quat = (math.cos(0.25), 0.0, 0.0, math.sin(0.25))  # 0.5 rad about z
    PoseWriter(world).apply(
        data, NaoPose({"HeadYaw": 0.4, "LKneePitch": 1.1}, (1.0, -2.0, 0.31), quat)
    )

    torso = world.body("torso").id
    np.testing.assert_allclose(data.xpos[torso], (1.0, -2.0, 0.31))
    np.testing.assert_allclose(data.xquat[torso], quat, atol=1e-12)
    assert data.qpos[world.jnt_qposadr[world.joint("HeadYaw").id]] == pytest.approx(0.4)
    assert data.qpos[world.jnt_qposadr[world.joint("LKneePitch").id]] == pytest.approx(
        1.1
    )
    # The head turned 0.5 + 0.4 rad about z in the world.
    head_x_axis = data.xmat[world.body("Head").id].reshape(3, 3)[:, 0]
    np.testing.assert_allclose(
        head_x_axis, (math.cos(0.9), math.sin(0.9), 0.0), atol=1e-9
    )


def test_pose_writer_poses_the_head_cameras(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing({}))
    top = data.cam("CameraTop")
    # Above the torso, at the front of the head, looking forward (+X) with a level horizon.
    assert top.xpos[2] > 0.3 + 0.15
    np.testing.assert_allclose(
        -top.xmat.reshape(3, 3)[:, 2], (1.0, 0.0, 0.0), atol=0.03
    )
    assert top.xmat.reshape(3, 3)[1, 0] == pytest.approx(
        -1.0, abs=1e-3
    )  # image right = robot's right (-Y)


def test_fingers_follow_their_hand(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    writer = PoseWriter(world)
    for opening in (0.0, 0.6, 1.0):
        writer.apply(data, _standing({"LHand": opening, "RHand": 1.0 - opening}))
        for side, value in (("L", opening), ("R", 1.0 - opening)):
            for finger in (f"{side}Finger11", f"{side}Finger23", f"{side}Thumb2"):
                assert data.qpos[
                    world.jnt_qposadr[world.joint(finger).id]
                ] == pytest.approx(0.999899 * value)


def test_pose_writer_ignores_unknown_joints_once_and_keeps_missing_ones(
    world: mujoco.MjModel, caplog: pytest.LogCaptureFixture
):
    data = mujoco.MjData(world)
    writer = PoseWriter(world)
    writer.apply(data, _standing({"HeadPitch": 0.2, "LFoo": 1.0}))
    with caplog.at_level(logging.INFO, logger="naoqi_viewer.model"):
        writer.apply(data, _standing({"HeadYaw": -0.5, "LFoo": 2.0}))
        writer.apply(data, _standing({"LFoo": 3.0}))
    assert data.qpos[world.jnt_qposadr[world.joint("HeadPitch").id]] == pytest.approx(
        0.2
    )
    assert data.qpos[world.jnt_qposadr[world.joint("HeadYaw").id]] == pytest.approx(
        -0.5
    )
    # Already logged by the first apply, so not again.
    assert not [r for r in caplog.records if "LFoo" in r.getMessage()]

    fresh = PoseWriter(world)
    with caplog.at_level(logging.INFO, logger="naoqi_viewer.model"):
        fresh.apply(data, _standing({"LFoo": 1.0}))
        fresh.apply(data, _standing({"LFoo": 1.0}))
    assert len([r for r in caplog.records if "LFoo" in r.getMessage()]) == 1


def test_pose_writer_writes_out_of_range_values_as_given(world: mujoco.MjModel):
    data = mujoco.MjData(world)
    hi = world.joint("HeadPitch").range[1]
    PoseWriter(world).apply(data, _standing({"HeadPitch": hi + 0.3}))
    assert data.qpos[world.jnt_qposadr[world.joint("HeadPitch").id]] == pytest.approx(
        hi + 0.3
    )


def test_nao_pose_from_naoqi_converts_the_torso_transform():
    angle = 0.7  # about y
    c, s = math.cos(angle), math.sin(angle)
    rows = [
        [c, 0.0, s, 0.1],
        [0.0, 1.0, 0.0, -0.2],
        [-s, 0.0, c, 0.33],
        [0.0, 0.0, 0.0, 1.0],
    ]
    transform = [v for row in rows for v in row]
    pose = NaoPose.from_naoqi(["HeadYaw", "HeadPitch"], [0.1, -0.2], transform)
    assert pose.angles == {"HeadYaw": 0.1, "HeadPitch": -0.2}
    assert pose.torso_pos == pytest.approx((0.1, -0.2, 0.33))
    assert pose.torso_quat == pytest.approx(
        (math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0)
    )


def test_nao_pose_from_naoqi_rejects_mismatched_names_and_angles():
    with pytest.raises(ValueError):
        NaoPose.from_naoqi(
            ["HeadYaw", "HeadPitch"],
            [0.1],
            [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
        )


def test_default_world_is_the_empty_scene_with_the_robot(world: mujoco.MjModel):
    assert world.geom("floor").type == mujoco.mjtGeom.mjGEOM_PLANE
    assert [n for n in _hinge_names(world) if n in JOINT_NAMES] == list(JOINT_NAMES)
    assert world.nu == 26
    assert {world.sensor(i).name for i in range(world.nsensor)} >= {
        "gyro",
        "accelerometer",
        "LFsrFL",
        "RFsrRR",
        "HeadYaw",
    }


def test_load_world_accepts_a_user_scene_file(tmp_path: Path):
    scene = tmp_path / "my_scene.xml"
    scene.write_text(
        '<mujoco><worldbody><geom name="table" type="box" pos="0.4 0 0.2" size="0.2 0.3 0.01"/></worldbody></mujoco>'
    )
    model = load_world(scene, variant="placeholder")
    assert model.geom("table").size[0] == pytest.approx(0.2)
    assert model.joint("HeadYaw").qposadr >= 0
    assert load_world(str(scene), variant="placeholder").ngeom == model.ngeom


def test_load_world_names_the_model_for_the_window_title():
    model = load_world(
        variant="placeholder", name="naoqi-viewer · mirror · tcp://127.0.0.1:9559"
    )
    assert (
        model.names.split(b"\0")[0].decode()
        == "naoqi-viewer · mirror · tcp://127.0.0.1:9559"
    )


def test_load_world_rejects_an_unknown_scene_name():
    with pytest.raises(ValueError, match="empty"):
        load_world("no-such-scene")


def test_variants_without_installed_meshes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    install_fake_release(tmp_path, monkeypatch)  # pinned, but never fetched
    assert resolve_variant() == "placeholder"
    assert resolve_variant("placeholder") == "placeholder"
    with pytest.raises(
        FileNotFoundError, match="naoqi-viewer fetch-meshes --robot nao"
    ):
        resolve_variant("aldebaran")
    with pytest.raises(FileNotFoundError, match="NAO meshes"):
        load_world(variant="aldebaran")
    with pytest.raises(FileNotFoundError, match="Pepper meshes.*--robot pepper"):
        load_world(variant="aldebaran", robot="pepper")


class _Terminal(io.StringIO):
    def isatty(self) -> bool:
        return True


def test_variants_with_installed_meshes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    install_fake_release(tmp_path, monkeypatch)
    meshes.fetch(robots=["nao"], stdin=_Terminal(_TWO_YES), stdout=io.StringIO())
    # Each robot's own meshes: the NAO's don't make a Pepper "aldebaran".
    assert resolve_variant("auto", "pepper") == "placeholder"
    assert resolve_variant() == "aldebaran"
    assert resolve_variant("aldebaran") == "aldebaran"
    assert resolve_variant("placeholder") == "placeholder"

    def visual_types(model: mujoco.MjModel) -> set[int]:
        return {
            int(model.geom_type[g])
            for g in range(model.ngeom)
            if model.geom_group[g] == 1
        }

    assert visual_types(load_world("table", variant="auto")) == {
        mujoco.mjtGeom.mjGEOM_MESH
    }
    assert mujoco.mjtGeom.mjGEOM_MESH not in visual_types(
        load_world(variant="placeholder")
    )
    meshes.fetch(robots=["pepper"], stdin=_Terminal(_TWO_YES), stdout=io.StringIO())
    assert visual_types(load_world(variant="auto", robot="pepper")) == {
        mujoco.mjtGeom.mjGEOM_MESH
    }


@pytest.mark.parametrize("robot", ["nao", "pepper"])
def test_visual_and_collision_geoms_are_separated(robot: Robot):
    spec = mujoco.MjSpec.from_file(str(ROBOTS[robot].model_file))
    model = spec.compile()
    visual = [g for g in spec.geoms if g.classname.name == f"{robot}_visual"]
    assert visual
    for geom in spec.geoms:
        compiled = model.geom(geom.name) if geom.name else None
        assert geom.classname.name in (
            f"{robot}_visual",
            f"{robot}_collision",
            f"{robot}_touch",
            f"{robot}_display",  # a Pepper's tablet display (screen.md)
        )
        if compiled is not None and geom.classname.name == f"{robot}_visual":
            assert (compiled.group, compiled.contype, compiled.conaffinity) == (1, 0, 0)
        if compiled is not None and geom.classname.name == f"{robot}_touch":
            assert (compiled.group, compiled.contype, compiled.conaffinity) == (4, 0, 0)
        if compiled is not None and geom.classname.name == f"{robot}_display":
            assert (compiled.group, compiled.contype, compiled.conaffinity) == (2, 0, 0)
    for g in range(model.ngeom):
        assert model.geom_group[g] in (1, 2, 3, 4)
        if model.geom_group[g] in (1, 2, 4):
            assert model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0
        else:
            assert model.geom_contype[g] != 0


def test_head_cameras_do_not_see_the_robots_own_head(
    any_world: tuple[Robot, mujoco.MjModel],
):
    _, world = any_world
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing({}))
    head_bodies = {world.body("Head").id, world.body("Neck").id}
    visible_groups = np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8)
    geom_id = np.zeros(1, dtype=np.int32)
    for camera in ("CameraTop", "CameraBottom"):
        cam = data.cam(camera)
        rot = cam.xmat.reshape(3, 3)
        half_v = math.radians(world.cam(camera).fovy[0]) / 2
        half_h = math.atan(math.tan(half_v) * 4 / 3)  # 4:3 images
        for u in np.linspace(-1, 1, 9):
            for v in np.linspace(-1, 1, 9):
                direction = rot @ np.array(
                    [math.tan(half_h) * u, math.tan(half_v) * v, -1.0]
                )
                mujoco.mj_ray(
                    world, data, cam.xpos, direction, visible_groups, 1, -1, geom_id
                )
                if geom_id[0] >= 0:
                    assert world.geom_bodyid[geom_id[0]] not in head_bodies, (
                        camera,
                        u,
                        v,
                    )


# --- Touch zones ----------------------------------------------------------------------


def _touch_zone_ids(model: mujoco.MjModel, robot: Robot = "nao") -> dict[str, int]:
    return {
        name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        for name in ROBOTS[robot].touch_zones
    }


# Each robot's touch sensors (14 on a NAO, 8 on a Pepper), each on the body that carries it.
_TOUCH_BODIES: dict[Robot, tuple[int, dict[str, str]]] = {
    "nao": (
        14,
        {
            "Head": "Head",
            "LHand": "l_wrist",
            "RHand": "r_wrist",
            "LFoot": "l_ankle",
            "RFoot": "r_ankle",
            "ChestBoard": "torso",
        },
    ),
    "pepper": (
        8,
        {"Head": "Head", "LHand": "l_wrist", "RHand": "r_wrist", "Platform": "Tibia"},
    ),
}


def test_the_touch_zones_of_every_robot_in_one_mapping():
    for robot, entry in ROBOTS.items():
        for name, key in entry.touch_zones.items():
            assert TOUCH_ZONES[name] == key, (robot, name)
    assert len(TOUCH_ZONES) == len(
        set(ROBOTS["nao"].touch_zones) | set(ROBOTS["pepper"].touch_zones)
    )
    # A Pepper's bumpers, keyed as NAOqi keys them.
    assert ROBOTS["pepper"].touch_zones["touch_Platform_FrontLeft_Bumper"] == (
        "Device/SubDeviceList/Platform/FrontLeft/Bumper/Sensor/Value"
    )


@pytest.mark.parametrize("robot", ["nao", "pepper"])
def test_every_naoqi_touch_sensor_has_a_zone_on_its_body(robot: Robot):
    model = mujoco.MjSpec.from_file(str(ROBOTS[robot].model_file)).compile()
    count, bodies = _TOUCH_BODIES[robot]
    zones = ROBOTS[robot].touch_zones
    assert len(zones) == count
    for name, geom in _touch_zone_ids(model, robot).items():
        key = zones[name]
        assert geom >= 0, name
        assert key.startswith("Device/SubDeviceList/") and key.endswith("/Sensor/Value")
        part = key.removeprefix("Device/SubDeviceList/").split("/")[0]
        assert model.body(int(model.geom_bodyid[geom])).name == bodies[part], name
        assert (model.geom_group[geom], model.geom_contype[geom]) == (4, 0)


def test_each_zone_covers_its_placeholder_part(
    any_world: tuple[Robot, mujoco.MjModel],
):
    robot, world = any_world
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing({}))
    zones = _touch_zone_ids(world, robot)
    fromto = np.zeros(6)
    for name, zone in zones.items():
        part = mujoco.mj_name2id(
            world, mujoco.mjtObj.mjOBJ_GEOM, name.replace("touch_", "pad_")
        )
        assert part >= 0 and world.geom_group[part] == 1, name
        assert mujoco.mj_geomDistance(world, data, zone, part, 0.01, fromto) <= 0, name
        # And on its own sensor only: no zone reaches another sensor's part.
        for other in zones:
            if other != name:
                other_part = world.geom(other.replace("touch_", "pad_")).id
                assert (
                    mujoco.mj_geomDistance(world, data, zone, other_part, 0.01, fromto)
                    > 0
                ), (name, other)


def test_the_zones_stay_with_aldebarans_meshes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    install_fake_release(tmp_path, monkeypatch)
    meshes.fetch(stdin=_Terminal(_TWO_YES), stdout=io.StringIO())
    for robot in ROBOTS:
        model = load_world(variant="aldebaran", robot=robot)
        assert all(geom >= 0 for geom in _touch_zone_ids(model, robot).values())
        # The placeholder's drawn parts go with the placeholder.
        assert (
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_Head_Front") == -1
        )


def test_head_cameras_see_none_of_the_heads_touch_zones_or_parts(
    any_world: tuple[Robot, mujoco.MjModel],
):
    # The head's own sensors sit above the cameras and must stay out of their view. A hand's
    # can be seen, as the real hand is (the arms point forward at the zero pose).
    robot, world = any_world
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing({}))
    head = world.body("Head").id
    names = [
        name for name in ROBOTS[robot].touch_zones if world.geom(name).bodyid[0] == head
    ]
    assert len(names) == 3
    touch = {world.geom(n).id for n in names} | {
        world.geom(n.replace("touch_", "pad_")).id for n in names
    }
    with_zones = np.array([1, 1, 1, 0, 1, 0], dtype=np.uint8)
    geom_id = np.zeros(1, dtype=np.int32)
    for camera in ("CameraTop", "CameraBottom"):
        cam = data.cam(camera)
        rot = cam.xmat.reshape(3, 3)
        half_v = math.radians(world.cam(camera).fovy[0]) / 2
        half_h = math.atan(math.tan(half_v) * 4 / 3)  # 4:3 images
        for u in np.linspace(-1, 1, 33):
            for v in np.linspace(-1, 1, 33):
                direction = rot @ np.array(
                    [math.tan(half_h) * u, math.tan(half_v) * v, -1.0]
                )
                mujoco.mj_ray(
                    world, data, cam.xpos, direction, with_zones, 1, -1, geom_id
                )
                assert geom_id[0] not in touch, (camera, u, v)


def _in_body(data: mujoco.MjData, body: int, world_point: np.ndarray) -> np.ndarray:
    """A world point in a body's frame, as MuJoCo's selection gives a clicked point."""
    return data.xmat[body].reshape(3, 3).T @ (world_point - data.xpos[body])


def _thin_axis(
    model: mujoco.MjModel, data: mujoco.MjData, geom: int
) -> tuple[np.ndarray, float]:
    """The zone's thinnest axis in the world, and its half-size along it."""
    size = model.geom_size[geom]
    if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        axis, half = 2, size[1]
    else:
        axis = int(np.argmin(size))
        half = size[axis]
    return data.geom_xmat[geom].reshape(3, 3)[:, axis], float(half)


@pytest.mark.parametrize(
    "angles",
    [
        {},
        {
            "HeadYaw": 0.8,
            "HeadPitch": -0.4,
            "LShoulderPitch": -1.0,
            "RElbowRoll": 1.2,
            "LKneePitch": 0.9,  # a NAO's
            "HipPitch": -0.3,  # a Pepper's
        },
    ],
    ids=["zero pose", "moved pose"],
)
def test_a_point_on_a_zone_names_that_zone(
    any_world: tuple[Robot, mujoco.MjModel], angles: dict[str, float]
):
    robot, world = any_world
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing(angles))
    for name in ROBOTS[robot].touch_zones:
        geom = world.geom(name).id
        body = int(world.geom_bodyid[geom])
        centre = data.geom_xpos[geom].copy()
        axis, half = _thin_axis(world, data, geom)
        # Its centre, and a click just off its surface, inside the margin.
        assert touch_zone_at(world, data, body, _in_body(data, body, centre)) == name
        surface = centre + axis * (half + 0.8 * TOUCH_MARGIN)
        assert touch_zone_at(world, data, body, _in_body(data, body, surface)) == name
        # Two centimetres off it, nothing.
        away = centre + axis * (half + TOUCH_MARGIN + 0.02)
        assert touch_zone_at(world, data, body, _in_body(data, body, away)) is None


def test_a_point_names_only_its_own_bodys_zones(
    any_world: tuple[Robot, mujoco.MjModel],
):
    _, world = any_world
    data = mujoco.MjData(world)
    PoseWriter(world).apply(data, _standing({}))
    head_front = world.geom("touch_Head_Front").id
    torso = world.body("torso").id
    point = _in_body(data, torso, data.geom_xpos[head_front])
    assert touch_zone_at(world, data, torso, point) is None
    # The arm carries no zone: a click on it is no touch.
    bicep = world.body("LBicep").id
    assert touch_zone_at(world, data, bicep, np.zeros(3)) is None


def test_each_zone_names_its_sensor():
    assert TOUCH_SENSORS["touch_Head_Front"] == "Head/Touch/Front"
    assert TOUCH_SENSORS["touch_RFoot_Bumper_Left"] == "RFoot/Bumper/Left"
    # A Pepper's base bumpers: ALTouch's names, not their keys' (Platform/<side>/Bumper).
    assert TOUCH_SENSORS["touch_Platform_FrontLeft_Bumper"] == "Bumper/FrontLeft"
    assert TOUCH_SENSORS["touch_Platform_Back_Bumper"] == "Bumper/Back"
    assert set(TOUCH_SENSORS) == set(TOUCH_ZONES)
    for zone, key in TOUCH_ZONES.items():
        if not zone.startswith("touch_Platform_"):
            assert key == f"Device/SubDeviceList/{TOUCH_SENSORS[zone]}/Sensor/Value"
