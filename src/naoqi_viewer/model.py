"""The robots' models (a NAO, a Pepper): loading one into a scene, and writing NAOqi poses
into MuJoCo state."""

import logging
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np

from naoqi_viewer import meshes
from naoqi_viewer import props as _props
from naoqi_viewer.config import ROBOT_NAMES, Robot
from naoqi_viewer.screen import fit_display

_log = logging.getLogger(__name__)

_PACKAGE_DIR = Path(__file__).parent
_MODELS_DIR = _PACKAGE_DIR / "models"
_SCENES_DIR = _PACKAGE_DIR / "scenes"
_DEFAULT_SCENE = "empty"

# The 26 H25 body joints, named and ordered as ALMotion.getBodyNames("Body").
JOINT_NAMES: tuple[str, ...] = (
    "HeadYaw", "HeadPitch",
    "LShoulderPitch", "LShoulderRoll", "LElbowYaw", "LElbowRoll", "LWristYaw", "LHand",
    "LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
    "RHipYawPitch", "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll",
    "RShoulderPitch", "RShoulderRoll", "RElbowYaw", "RElbowRoll", "RWristYaw", "RHand",
)  # fmt: skip

# A Pepper's 17 body joints and 3 wheels, named and ordered as its ALMotion.getBodyNames("Body").
PEPPER_JOINT_NAMES: tuple[str, ...] = (
    "HeadYaw", "HeadPitch",
    "LShoulderPitch", "LShoulderRoll", "LElbowYaw", "LElbowRoll", "LWristYaw", "LHand",
    "HipRoll", "HipPitch", "KneePitch",
    "RShoulderPitch", "RShoulderRoll", "RElbowYaw", "RElbowRoll", "RWristYaw", "RHand",
    "WheelFL", "WheelFR", "WheelB",
)  # fmt: skip

Variant = Literal["auto", "placeholder", "aldebaran"]


def resolve_variant(
    variant: Variant = "auto", robot: Robot = "nao"
) -> Literal["placeholder", "aldebaran"]:
    """Pick a robot's visuals: its Aldebaran meshes when installed, the placeholder otherwise."""
    if variant == "placeholder":
        return "placeholder"
    if variant == "auto":
        return "aldebaran" if meshes.installed(robot) is not None else "placeholder"
    if variant == "aldebaran":
        if meshes.installed(robot) is None:
            raise FileNotFoundError(
                f"Aldebaran's {ROBOT_NAMES[robot]} meshes are not installed; "
                f"run `naoqi-viewer fetch-meshes --robot {robot}` first"
            )
        return "aldebaran"
    raise ValueError(
        f"unknown variant {variant!r}; expected 'auto', 'placeholder' or 'aldebaran'"
    )


# NAO's touch sensors: each zone geom of nao.xml (class nao_touch), and the ALMemory key of the
# sensor it stands for, so a click on a zone can name what it presses.
_TOUCH_SENSORS = (
    "Head/Touch/Front", "Head/Touch/Middle", "Head/Touch/Rear",
    "LHand/Touch/Back", "LHand/Touch/Left", "LHand/Touch/Right",
    "RHand/Touch/Back", "RHand/Touch/Left", "RHand/Touch/Right",
    "LFoot/Bumper/Left", "LFoot/Bumper/Right",
    "RFoot/Bumper/Left", "RFoot/Bumper/Right",
    "ChestBoard/Button",
)  # fmt: skip
# A Pepper's: its head and hands as a NAO's are named, and the base's three bumpers, whose keys are
# Platform/<side>/Bumper (ALTouch names them Bumper/<side>).
_PEPPER_TOUCH_SENSORS = (
    "Head/Touch/Front", "Head/Touch/Middle", "Head/Touch/Rear",
    "LHand/Touch/Back", "RHand/Touch/Back",
    "Platform/FrontLeft/Bumper", "Platform/FrontRight/Bumper", "Platform/Back/Bumper",
)  # fmt: skip


def _touch_zones(sensors: Sequence[str]) -> dict[str, str]:
    return {
        "touch_" + sensor.replace("/Touch/", "_").replace("/", "_"): (
            f"Device/SubDeviceList/{sensor}/Sensor/Value"
        )
        for sensor in sensors
    }


# Every robot's zones in one mapping: a zone name means the same key on every robot, and a
# compiled model holds only its own robot's zones.
TOUCH_ZONES: Mapping[str, str] = {
    **_touch_zones(_TOUCH_SENSORS),
    **_touch_zones(_PEPPER_TOUCH_SENSORS),
}


def _altouch_name(sensor: str) -> str:
    """A sensor as ALTouch names it: its key's own name, but Bumper/<side> for a Pepper's base
    bumpers, whose keys are Platform/<side>/Bumper."""
    parts = sensor.split("/")
    if parts[0] == "Platform":
        return f"Bumper/{parts[1]}"
    return sensor


# Each zone's sensor as ALTouch names it ("Head/Touch/Front", "Bumper/FrontLeft"), every robot's.
TOUCH_SENSORS: Mapping[str, str] = {
    "touch_" + sensor.replace("/Touch/", "_").replace("/", "_"): _altouch_name(sensor)
    for sensor in (*_TOUCH_SENSORS, *_PEPPER_TOUCH_SENSORS)
}
TOUCH_MARGIN = (
    0.005  # m: a zone's shape grown by this much on every side takes the clicks
)


def _half_extents(model: mujoco.MjModel, geom: int) -> np.ndarray:
    """A zone's half-extents along its own axes, grown by the margin."""
    size = model.geom_size[geom]
    if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        size = np.array([size[0], size[0], size[1]])
    return size + TOUCH_MARGIN


def _zone_norm(model: mujoco.MjModel, geom: int, local: np.ndarray) -> float:
    """How far `local` (in the zone's frame) is from its centre, 1 on the grown shape's surface."""
    scaled = np.abs(local) / _half_extents(model, geom)
    kind = model.geom_type[geom]
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        return float(scaled.max())
    if kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return float(max(np.hypot(scaled[0], scaled[1]), scaled[2]))
    return float(np.linalg.norm(scaled))  # ellipsoid


def touch_zone_at(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body: int,
    point: Sequence[float] | np.ndarray,
) -> str | None:
    """The touch zone a point lands on, given in the frame of `body` of the posed model, as
    MuJoCo's selection gives a clicked point; None when it lands on none of that body's zones."""
    world = data.xpos[body] + data.xmat[body].reshape(3, 3) @ np.asarray(point, float)
    best: tuple[float, str] | None = None
    for name in TOUCH_ZONES:
        geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        if geom < 0 or model.geom_bodyid[geom] != body:
            continue
        local = data.geom_xmat[geom].reshape(3, 3).T @ (world - data.geom_xpos[geom])
        norm = _zone_norm(model, geom, local)
        if norm <= 1.0 and (best is None or norm < best[0]):
            best = (norm, name)
    return None if best is None else best[1]


@dataclass(frozen=True)
class RobotModel:
    """A robot naoqi-viewer draws, and the tables that go with its model (model.md)."""

    robot: Robot
    name: str  # for people: "NAO", "Pepper"
    model_file: Path
    joint_names: tuple[str, ...]  # in getBodyNames("Body") order
    touch_zones: Mapping[str, str]  # zone geom name -> ALMemory key
    effectors: tuple[str, ...]  # check-model's effector sites
    visual_class: str  # the placeholder visuals' default class
    view_distance: float  # m, the window camera's distance to the torso


ROBOTS: Mapping[Robot, RobotModel] = {
    "nao": RobotModel(
        robot="nao",
        name=ROBOT_NAMES["nao"],
        model_file=_MODELS_DIR / "nao.xml",
        joint_names=JOINT_NAMES,
        touch_zones=_touch_zones(_TOUCH_SENSORS),
        effectors=("Head", "LArm", "RArm", "LLeg", "RLeg"),
        visual_class=meshes.visual_class("nao"),
        view_distance=1.3,
    ),
    "pepper": RobotModel(
        robot="pepper",
        name=ROBOT_NAMES["pepper"],
        model_file=_MODELS_DIR / "pepper.xml",
        joint_names=PEPPER_JOINT_NAMES,
        touch_zones=_touch_zones(_PEPPER_TOUCH_SENSORS),
        effectors=("Head", "LArm", "RArm", "Leg"),
        visual_class=meshes.visual_class("pepper"),
        view_distance=2.6,
    ),
}
_BODY_JOINTS = frozenset(name for r in ROBOTS.values() for name in r.joint_names)
# RobotConfig/Body/Type -> robot, case ignored: a Pepper's NAOqi names its body Juliette.
_TYPES: Mapping[str, Robot] = {"nao": "nao", "juliette": "pepper", "pepper": "pepper"}


def robot_for_type(robot_type: str | None) -> Robot | None:
    """The robot a NAOqi's RobotConfig/Body/Type names; None for a type naoqi-viewer doesn't
    draw, or none."""
    if robot_type is None:
        return None
    return _TYPES.get(robot_type.strip().lower())


def _scene_path(scene: str | Path | None) -> Path:
    if isinstance(scene, Path):
        return scene
    name = _DEFAULT_SCENE if scene is None else scene
    if name.endswith(".xml"):
        return Path(name)
    path = _SCENES_DIR / f"{name}.xml"
    if not path.is_file():
        bundled = sorted(p.stem for p in _SCENES_DIR.glob("*.xml"))
        raise ValueError(
            f"unknown scene {name!r}; bundled scenes: {', '.join(bundled)} (or pass a path to an MJCF file)"
        )
    return path


def load_world(
    scene: str | Path | None = None,
    variant: Variant = "auto",
    name: str | None = None,
    *,
    robot: Robot = "nao",
    props: bool = False,
) -> mujoco.MjModel:
    """Compile a scene (bundled name or MJCF path, default "empty") with a robot attached to it.

    `name` becomes the compiled model's name, which MuJoCo's viewer shows as its window title.
    `props` appends the props pool (sim mode, props.md): hidden faces and objects a caller shows
    and moves at runtime.
    """
    resolved = resolve_variant(variant, robot)
    world = mujoco.MjSpec.from_file(str(_scene_path(scene)))
    if name is not None:
        world.modelname = name
    spec = mujoco.MjSpec.from_file(str(ROBOTS[robot].model_file))
    if resolved == "aldebaran":
        directory = meshes.installed(robot)
        assert directory is not None  # resolve_variant checked it
        meshes.apply_visuals(spec, directory, robot)
    # An empty prefix keeps the robot's names (joints, cameras, sites) as in its model.
    world.worldbody.add_frame().attach_body(spec.body("torso"), "", "")
    if props:
        _props.add_pool(world)
    compiled = world.compile()
    if resolved == "aldebaran":
        meshes.fit_touch_zones(compiled)
    fit_display(compiled)  # onto either visual's screen
    return compiled


@dataclass(frozen=True)
class NaoPose:
    """A NAOqi pose: body joint angles and the torso's world pose."""

    angles: Mapping[str, float]  # joint name -> rad (LHand/RHand: 0..1 open fraction)
    torso_pos: tuple[float, float, float]  # m, world frame
    torso_quat: tuple[float, float, float, float]  # w, x, y, z

    @classmethod
    def from_naoqi(
        cls,
        names: Sequence[str],
        angles: Sequence[float],
        torso_transform: Sequence[float],
    ) -> "NaoPose":
        """Build a pose from getBodyNames, getAngles and getTransform("Torso", ...) (16 floats, row-major 4x4)."""
        matrix = np.asarray(torso_transform, dtype=float).reshape(4, 4)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, matrix[:3, :3].flatten())
        x, y, z = (float(v) for v in matrix[:3, 3])
        w, qx, qy, qz = (float(v) for v in quat)
        return cls(
            angles={
                name: float(angle) for name, angle in zip(names, angles, strict=True)
            },
            torso_pos=(x, y, z),
            torso_quat=(w, qx, qy, qz),
        )


@dataclass(frozen=True)
class _Follower:
    """A joint driven by another through a joint equality (the fingers following their hand)."""

    qpos_adr: int
    leader_adr: int
    qpos0: float
    leader_qpos0: float
    coefs: tuple[float, ...]


class PoseWriter:
    """Writes NaoPoses into an MjData of a model loaded with load_world."""

    def __init__(self, model: mujoco.MjModel) -> None:
        self._model = model
        self._root_adr = int(model.jnt_qposadr[model.joint("root").id])
        self._joint_adr = {
            name: int(model.jnt_qposadr[model.joint(name).id])
            for name in _BODY_JOINTS
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) >= 0
        }
        self._followers: list[_Follower] = []
        for i in range(model.neq):
            if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT:
                continue
            follower, leader = int(model.eq_obj1id[i]), int(model.eq_obj2id[i])
            # Body joints (RHipYawPitch included) are taken as NAOqi reports them.
            if model.joint(follower).name in _BODY_JOINTS:
                continue
            self._followers.append(
                _Follower(
                    qpos_adr=int(model.jnt_qposadr[follower]),
                    leader_adr=int(model.jnt_qposadr[leader]),
                    qpos0=float(model.qpos0[model.jnt_qposadr[follower]]),
                    leader_qpos0=float(model.qpos0[model.jnt_qposadr[leader]]),
                    coefs=tuple(float(c) for c in model.eq_data[i][:5]),
                )
            )
        self._ignored: set[str] = set()

    def apply(self, data: mujoco.MjData, pose: NaoPose) -> None:
        """Write the pose into data.qpos, couple the fingers, and update positions and cameras."""
        qpos = data.qpos
        qpos[self._root_adr : self._root_adr + 3] = pose.torso_pos
        qpos[self._root_adr + 3 : self._root_adr + 7] = pose.torso_quat
        for name, angle in pose.angles.items():
            adr = self._joint_adr.get(name)
            if adr is None:
                if name not in self._ignored:
                    self._ignored.add(name)
                    _log.info("ignoring joint %r, unknown to the model", name)
                continue
            qpos[adr] = angle
        for f in self._followers:
            x = qpos[f.leader_adr] - f.leader_qpos0
            qpos[f.qpos_adr] = f.qpos0 + sum(c * x**k for k, c in enumerate(f.coefs))
        mujoco.mj_kinematics(self._model, data)
        # mj_kinematics leaves cameras alone; the head cameras' renders need them posed too.
        mujoco.mj_camlight(self._model, data)
