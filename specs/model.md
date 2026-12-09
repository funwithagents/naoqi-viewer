---
code:
  - src/naoqi_viewer/model.py
  - src/naoqi_viewer/models/nao.xml
  - src/naoqi_viewer/models/pepper.xml
  - src/naoqi_viewer/scenes/empty.xml
  - third_party/nao_description/nao.urdf
  - third_party/pepper_description/pepper.urdf
tests:
  - tests/test_model.py
---

# Model

**Status:** Implemented

## Purpose

The robots as MuJoCo models, and the one place that turns a NAOqi pose into MuJoCo state. naoqi-viewer draws two robots, a **NAO** and a **Pepper**, each with its own committed model. Every other part of naoqi-viewer (the viewer, check-model) loads a robot and poses it through this module. The committed models draw the robots with styled placeholder shapes of our own, so they ship under Apache-2.0. When the user has installed Aldebaran's meshes of a robot ([meshes.md](meshes.md)), its model is loaded with those meshes in place of the placeholder shapes.

The sections below describe the NAO's model first; the Pepper's follows the same rules, and "The Pepper" says where it differs.

## Decided

### One committed model, maintained by hand

- `src/naoqi_viewer/models/nao.xml` is the NAO model. It sits inside the package so it ships in the wheel. The NAO doesn't change, so there is no build tool: the file is the source of truth and is edited by hand (for example, when `check-model` finds a wrong effector offset).
- **Origin**: it is converted once from the NAO V5 (H25) URDF of [ros-naoqi/nao_robot](https://github.com/ros-naoqi/nao_robot) (BSD-3-Clause), file `nao_description/urdf/naoV50_generated_urdf/nao.urdf` (already expanded from xacro) at commit `67476469a1371b00b17538eb6ea336367ece7d44`, during the model's implementation plan. That conversion (MuJoCo's URDF importer plus manual edits) is a one-off step of the plan, not code kept in the repository.
- **Provenance**: the URDF stays vendored at `third_party/nao_description/nao.urdf`, with its `LICENSE` next to it and a `SOURCE` file recording the upstream repository, commit and path. `THIRD_PARTY_NOTICES.md` carries the copyright notice. Nothing reads the URDF at runtime. Tests use it as a reference (see Tests below).
- The URDF provides the kinematics (link frames, joint axes, limits), masses and inertias. Its `<visual>` and `<collision>` mesh references (`package://nao_meshes/...`) are not used in `nao.xml`. Their file names and origins feed the Aldebaran visual table in [meshes.md](meshes.md).

### Model contents

- **Root**: `torso` body with a free joint named `root`. A world pose maps directly to `qpos[0:7]` as position, then quaternion `(w, x, y, z)`. The URDF's fixed `base_link` is folded into `torso`.
- **Joints**: the 26 H25 body joints, named exactly as NAOqi's `ALMotion.getBodyNames("Body")`, with ranges from the URDF limits. In NAOqi order:
  `HeadYaw HeadPitch LShoulderPitch LShoulderRoll LElbowYaw LElbowRoll LWristYaw LHand LHipYawPitch LHipRoll LHipPitch LKneePitch LAnklePitch LAnkleRoll RHipYawPitch RHipRoll RHipPitch RKneePitch RAnklePitch RAnkleRoll RShoulderPitch RShoulderRoll RElbowYaw RElbowRoll RWristYaw RHand`.
  `model.JOINT_NAMES` exposes this tuple.
- **Frames**: the URDF's massless fixed-joint links (cameras, effectors, sole frames) are not bodies in `nao.xml`; their poses become sites and cameras on the parent body. (MuJoCo's URDF importer merges static bodies by default, so the conversion must keep these frames, for example with `fusestatic="false"` or by reading them from the URDF directly.)
- **Hands**: `LHand` and `RHand` are joints with range `[0, 1]` (NAOqi's open fraction). The URDF finger joints are kept and follow the hand joint through its `mimic` multiplier and offset. In the URDF, `LHand` rotates the `l_gripper` frame itself, which NAOqi's arm effector doesn't do, so nothing but that dummy frame hangs off the hand joint: the effector sites sit on the wrist body (see Effector sites).
- **Couplings**: `LHipYawPitch`/`RHipYawPitch` (one motor) and the finger mimics are joint equality constraints in the model, for any future physics use. Since naoqi-viewer never steps physics, constraints are not enforced at render time. `PoseWriter` applies the finger couplings itself (see below). `RHipYawPitch` is taken as reported by NAOqi.
- **Collision geoms**: hand-tuned primitives: capsules for limbs, boxes for feet and torso, a sphere-capped capsule for the head. They sit in geom group 3, hidden by default, with contacts between adjacent bodies excluded. They are the same whichever visuals are loaded.
- **Visual geoms**: see Placeholder visuals below. Every visual geom is visual-only (`contype=conaffinity=0`) and in group 1.
- **Actuators**: one `position` actuator per joint, named after the joint, all in a default class `nao_joint` that holds `kp`, `forcerange` and `damping` as named parameters. The values are placeholders until system identification, and they are unused by the viewer.
- **Sensors**: `jointpos` per joint; `gyro` and `accelerometer` at the `imu` site in the torso; 4 `touch` sensors per foot on sites at the URDF FSR frames (`LFsrFL LFsrFR LFsrRL LFsrRR`, same for `R`). `touch` rather than `force`: a MuJoCo `force` sensor measures the whole body's interaction with its parent, so four on one foot would all read the same.
- **Cameras**: `CameraTop` and `CameraBottom` at the URDF camera frames, oriented so that MuJoCo's view (−Z forward, +Y up) matches the NAO image (not mirrored, horizon level when the head is level). `fovy` uses the V5 vertical field of view, 47.64°. A head camera's render must not show the robot's own head shell, with either set of visuals.
- **Effector sites**: `Head`, `LArm`, `RArm`, `LLeg`, `RLeg`, at the positions of NAOqi's end effectors for those chains (`Head` at the `Head` link frame, the arms at the URDF `l_gripper`/`r_gripper` offset but fixed to the wrist body, the legs at `l_sole`/`r_sole`), so [check_model.md](check_model.md) can compare `ALMotion.getTransform(name, FRAME_TORSO, True)` with the site frame directly. One deviation from the URDF: its `r_gripper` z offset is −0.01213 m, but `l_gripper`'s is −0.01231 m and NAOqi's `RArm` matches the left value. `check-model` measured 0.18 mm against NAOqi 2.1, so `RArm` uses −0.01231 m.
- **Masses and inertias** come from the URDF.

### Placeholder visuals

The default look of the robot: styled MuJoCo primitives that read as a NAO, authored by us under Apache-2.0. They are written directly in `nao.xml`, with no mesh files.

- **Shapes**, sized from the URDF link lengths and NAO's general proportions:
  - head: an ellipsoid shell, a little wider than deep; two eyes, each a dark ring around a grey LED face; grey ear speakers with a dark centre on the sides;
  - torso: a chest that narrows to the waist (a wide ellipsoid over a narrower belly), a battery bulge at the back, a grey waist band and white hips;
  - arms: sphere shoulders, capsule upper arms and forearms, a white hand cover over a grey palm, with finger capsules on the finger bodies, so `LHand`/`RHand` visibly open and close;
  - legs: grey hip, knee and ankle joints, with white ellipsoid shells over the thighs and the shins;
  - feet: a rounded white shoe (an ellipsoid over the instep, a flattened one for the foot) on a thin grey sole whose underside is the sole frame;
  - the touch sensors: head segments, hand pads, foot bumpers and the chest button (Touch zones, below).
- **Colors**: named materials `nao_white` (main shell), `nao_grey` (joints, palms, soles, ears, the touch parts), `nao_dark` (eye rings, speakers), `nao_eye` (the eyes' grey LED faces, the grey of the meshes' eyes, [meshes.md](meshes.md)). No shell colour: the placeholder is the same for every robot.
- **Class**: every placeholder visual geom is in the default class `nao_visual`. That is how [meshes.md](meshes.md) finds and removes them when Aldebaran's meshes are loaded instead.
- **Never derived from Aldebaran's meshes**: no tracing, decimating or fitting shapes to the mesh files. The meshes are CC BY-NC-ND (no derivatives), and the placeholders must stay our own Apache-2.0 work.

### Touch zones

A NAO senses touch in 14 places, each an ALMemory key under `Device/SubDeviceList/`: the three tactile segments on top of its head (`Head/Touch/Front`, `Middle`, `Rear`), three on the back of each hand (`LHand/Touch/Back`, `Left`, `Right`, the same for `RHand`), two bumpers at the front of each foot (`LFoot/Bumper/Left`, `Right`, the same for `RFoot`) and the chest button (`ChestBoard/Button`), each key ending in `/Sensor/Value`. The model marks where they are, so a later touch input ([viewer.md](viewer.md), Open questions) can turn a click on the robot into the key it presses.

- **Zones**: one geom per sensor, named after its key with `touch_` and underscores (`touch_Head_Front`, `touch_LHand_Back`, `touch_LFoot_Bumper_Left`, `touch_ChestBoard_Button`; their drawn parts on the placeholder are `pad_` instead of `touch_`), on the body that carries it (`Head`, the hands' `l_wrist`/`r_wrist`, the feet's `l_ankle`/`r_ankle`, `torso`). Each is a small primitive (a box, a flattened ellipsoid or a disc) placed from the URDF's frame for its sensor (`ChestButton_frame`, `LHandTouchLeft_frame`, …, whose x axis points out of the robot): its centre is where that axis, from the frame, meets the placeholder's surface, and it lies flat on that surface (a foot bumper only turns about the vertical). Never from the meshes. With Aldebaran's meshes loaded, each zone is moved in memory onto the mesh surface under it ([meshes.md](meshes.md), Loading), so it sits on whichever shell is drawn.
- They are in their own default class, `nao_touch`: geom group 4, hidden by default (MuJoCo's `4` key shows them), visual-only (`contype=conaffinity=0`) and translucent. Not being `nao_visual`, they **stay when Aldebaran's meshes are loaded**, so the zones are the same over either visual. Camera renders draw groups 0 to 2 only, so a frame never shows them.
- `model.TOUCH_ZONES: Mapping[str, str]` maps each zone geom's name to its ALMemory key (`"touch_Head_Front"` → `"Device/SubDeviceList/Head/Touch/Front/Sensor/Value"`), and `model.TOUCH_SENSORS: Mapping[str, str]` to the sensor's name, the key without its `Device/SubDeviceList/` prefix and `/Sensor/Value` suffix, as `ALTouch` names it (`"touch_Head_Front"` → `"Head/Touch/Front"`). Like `TOUCH_ZONES`, it holds every robot's zones; a Pepper's base bumpers are the one case where the name is not the key's: `ALTouch` names them `Bumper/<side>` (`"touch_Platform_FrontLeft_Bumper"` → `"Bumper/FrontLeft"`).
- **A point on a zone**: `touch_zone_at(model, data, body, point) -> str | None` answers the zone a point lands on, given in the frame of a body of the posed model (`data`), as MuJoCo's selection gives a clicked point ([viewer.md](viewer.md), Touch by double-click). Only that body's zones are candidates. The point lands on a zone when it lies inside the zone's shape grown by `TOUCH_MARGIN` (5 mm) along each of its axes: a box within its half-sizes plus the margin, an ellipsoid within its radii plus the margin, a cylinder within its radius and half-height plus the margin. A click lands on the drawn surface, which a zone lies flat on, so the margin covers the zone's thinness and the small gap between a zone and a mesh's curve. When a point is inside several, the one whose centre is nearest in the zone's own scale (the grown shape's normalised distance) wins; outside them all, `None`.
- **On the placeholder**, the sensors are also drawn, as `nao_visual` geoms of their own so they go with the placeholder: three grey segments along the top of the head, three small grey pads on each hand cover, where the URDF puts the sensors: `Back` on top (the palm faces down at the zero pose), `Left` and `Right` on the hand's sides, two grey bumpers at the rounded front of each foot, each turned to follow its curve, and a grey button disc on the chest. They give the placeholder the parts a later touch input will act on. The zones overlap them, a hair larger.
- **Tests**: every key of `TOUCH_ZONES` names a geom of class `nao_touch` in both variants; each zone overlaps its placeholder touch visual (`mj_geomDistance` at most 0); `touch_zone_at` names each zone of each robot at its centre and at a point on its surface, in the zero pose and in a moved one, and names none for a point on another body or a few centimetres off a zone; none of the head's zones and touch visuals is seen by a head camera at the zero pose (a hand's can be, as the real hand is: the arms point forward) (rays through a 33×33 grid of each image, `mj_ray`); the zones stay when Aldebaran's meshes are loaded (and sit on them, [meshes.md](meshes.md)).

### The robots

A robot is one of `Robot = Literal["nao", "pepper"]`. Each has its committed model and the tables that go with it, in `model.ROBOTS: Mapping[Robot, RobotModel]`:

```python
@dataclass(frozen=True)
class RobotModel:
    robot: Robot                         # "nao" | "pepper"
    name: str                            # for people: "NAO", "Pepper"
    model_file: Path                     # models/nao.xml, models/pepper.xml
    joint_names: tuple[str, ...]         # in getBodyNames("Body") order
    touch_zones: Mapping[str, str]       # zone geom name -> ALMemory key (Touch zones)
    effectors: tuple[str, ...]           # check-model's effector sites (check_model.md)
    visual_class: str                    # the placeholder visuals' default class: "nao_visual", "pepper_visual"
    view_distance: float                 # m, the window camera's distance to the torso (viewer.md)
```

- **Which robot a NAOqi runs** comes from its `RobotConfig/Body/Type` key ([source.md](source.md)): `robot_for_type(type) -> Robot | None` reads `Nao` as `"nao"`, and `Juliette` (the name a Pepper's NAOqi gives its body) or `Pepper` as `"pepper"`, case ignored; any other type, or none, is `None`. The viewer then shows a NAO ([api.md](api.md), "Which robot").
- `JOINT_NAMES` and `TOUCH_ZONES` stay as module constants: `JOINT_NAMES` is the NAO's, and `TOUCH_ZONES` is every robot's zones in one mapping. Zone names never clash between robots with different keys (a NAO's and a Pepper's `touch_Head_Front` are the same key), and a model holds only its own robot's zones, so code that looks a zone up by geom name in a compiled model works on either robot.

### The Pepper

`src/naoqi_viewer/models/pepper.xml` is the Pepper's model, under the same rules as `nao.xml`: committed, maintained by hand, kinematics from a vendored URDF, placeholder visuals of our own.

- **Origin**: converted once from [ros-naoqi/pepper_robot](https://github.com/ros-naoqi/pepper_robot), `pepper_description/urdf/pepper1.0_generated_urdf/pepper.urdf` (already expanded from xacro), at commit `60d4e08d9d46e7ac1f86b85dff6e0009d043fd1c` (recorded in `third_party/pepper_description/SOURCE`). The package's `package.xml` gives its license, Apache 2.0 (the repository has no LICENSE file): it is vendored with the URDF at `third_party/pepper_description/`, and `THIRD_PARTY_NOTICES.md` carries the notice. Nothing reads the URDF at runtime; the tests use it as a reference.
- **Which Pepper**: the URDF is named `JulietteY20MP`, the model of an earlier Pepper (body version 1.0.0), while a Pepper's NAOqi 2.5.10.7 and naoqi-sim run `JULIETTEY20B2C` (body 1.1.0), whose arms, hands, legs and base are later revisions. Their kinematics are the same as far as NAOqi computes them: `check-model` against naoqi-sim's Pepper (NAOqi 2.5.10.7, `JULIETTEY20B2C`) passes with every effector at 0.00 mm and within 0.06°, 30 random configurations (Dec 4, 2026), once the effector sites below sit where NAOqi puts them.
- **Root**: `torso` with the free joint `root`, as the NAO's. The URDF's `base_link` is folded into `torso`. The wheeled base hangs below the torso (`HipRoll` → `HipPitch` → `KneePitch` → `Tibia`), so a pose's torso transform places the whole robot, its base included.
- **Joints**: the 17 body joints and the 3 wheels, named as `ALMotion.getBodyNames("Body")` names them on a Pepper, in its order:
  `HeadYaw HeadPitch LShoulderPitch LShoulderRoll LElbowYaw LElbowRoll LWristYaw LHand HipRoll HipPitch KneePitch RShoulderPitch RShoulderRoll RElbowYaw RElbowRoll RWristYaw RHand WheelFL WheelFR WheelB`.
  Ranges from the URDF, except `HeadPitch`, whose upper limit is NAOqi's (`0.4451` rad, against the URDF's `0.637045`, read with `ALMotion.getLimits` on naoqi-sim's Pepper, Dec 4, 2026). The wheels are unlimited hinges (the URDF's `continuous`), written as NAOqi reports them.
- **Hands**: `LHand` and `RHand` range over `[0.02, 0.98]` as on NAOqi; the URDF's four fingers and thumb of each hand follow their hand through its `mimic` (multiplier `0.872665`), as joint equalities, applied by `PoseWriter` as for the NAO.
- **Cameras**: `CameraTop` and `CameraBottom` at the URDF frames `CameraTop_frame` and `CameraBottom_frame`, oriented as the NAO's. `fovy` is the vertical field of view NAOqi reports for both on a Pepper, 44.3° (`ALVideoDevice.getVerticalFOV`, 57.2° across; read on naoqi-sim's Pepper, Dec 4, 2026). The depth and stereo cameras are not in the model yet.
- **Effector sites**: `Head`, `LArm`, `RArm` and `Leg`, NAOqi's four chains on a Pepper, at the points `ALMotion.getTransform(name, FRAME_TORSO, True)` reports, measured on naoqi-sim's Pepper (constant over poses, Dec 4, 2026): `Head` at the `HeadYaw` joint's origin; `LArm` and `RArm` at `(0.0695, 0, -0.0303)` in the wrist body, not at the URDF's `l_gripper`/`r_gripper` (`(0.025, 0, 0)`, 53.8 mm away); `Leg` at `(0.0062, 0, -0.334)` in `Tibia`, 6.2 mm ahead of the URDF's `base_footprint`. The tests hold these as the deviations from the URDF.
- **Sensors**: `jointpos` per joint, `gyro` and `accelerometer` at the `imu` site (`ImuTorsoAccelerometer_frame`).
- **Collision geoms**: primitives in group 3, as the NAO's.
- **Touch zones**: a Pepper's 8 touch sensors (`ALTouch.getSensorList` on naoqi-sim's Pepper): `Head/Touch/Front`, `Middle`, `Rear`, `LHand/Touch/Back`, `RHand/Touch/Back`, and the base's three bumpers, whose keys are `Platform/FrontLeft/Bumper`, `Platform/FrontRight/Bumper` and `Platform/Back/Bumper` (`ALTouch` names them `Bumper/FrontLeft`, `Bumper/FrontRight`, `Bumper/Back`). Zones named after the keys as the NAO's (`touch_Head_Front`, `touch_LHand_Back`, `touch_Platform_FrontLeft_Bumper`), each on the body that carries it (`Head`, `l_wrist`/`r_wrist`, `Tibia`), placed from the URDF's frame for it (`HeadTouchFront_frame`, `LHandTouchBack_frame`, `BumperFL_frame`, …) onto the placeholder's surface, in class `pepper_touch` (group 4, as `nao_touch`). The URDF's `ChestButton_frame` has no zone: `ALTouch` does not list a chest button on a Pepper.
- **The tablet's display**: the box `tablet_display` over the tablet's screen, in class `pepper_display` (group 2, visual-only), textured with the pictures a caller sends; not being `pepper_visual`, it stays with Aldebaran's meshes, and it is laid at load on the tablet drawn ([screen.md](screen.md)).
- **Placeholder visuals** (class `pepper_visual`, materials `pepper_white`, `pepper_grey`, `pepper_dark`, `pepper_eye`, `pepper_screen`), sized from the URDF's link lengths and a Pepper's general proportions, never from the meshes:
  - head: a rounded shell, two eyes (a dark ring around a grey LED face), a grey speaker on each side, the three head touch segments on top;
  - torso: a chest with the tablet on its front (a dark screen in a grey frame at the URDF's `Tablet_frame`, tilted up), narrowing to the hip;
  - arms: sphere shoulders, capsule upper arms and forearms, a hand with a white back (its touch pad on it) and grey fingers on the finger bodies, so the hands open and close;
  - the leg: a grey hip joint, a white thigh, and below the knee a white skirt widening to the round base, three grey bumper pads on its edge and three grey wheels under it.
- A Pepper's shell has no coloured parts: the placeholder is white, as the robot.

### Visuals: `placeholder` and `aldebaran`

Each robot's model has one set of kinematics, and two possible visuals, chosen when the world is loaded:

- `"placeholder"`: the robot's model as committed.
- `"aldebaran"`: the model with its placeholder visuals (`nao_visual`, `pepper_visual`) replaced by Aldebaran's meshes of that robot, from the user's local install ([meshes.md](meshes.md)).
- `"auto"`: `"aldebaran"` when that robot's meshes are installed, `"placeholder"` otherwise: a Pepper without its meshes shows its placeholder even when the NAO's are installed.

Kinematics, joints, sensors, cameras and collision geoms are therefore identical whichever visuals are loaded.

### Scenes

The model holds the robot only. A scene is an MJCF file with the world around it (floor, lights, objects). `load_world(scene, variant, robot=...)` attaches the robot into the scene with `MjSpec.attach`, so any scene works with either variant. Scenes ship in `src/naoqi_viewer/scenes/`. `empty.xml` (checker floor, one light) is the default; the other bundled scenes are listed in [api.md](api.md). `load_world` takes a bundled scene name or a path to a user file. With `props=True` (sim mode) it also appends the props pool to the scene's spec before compiling, hidden mocap bodies a caller shows and moves at runtime ([props.md](props.md)); mirror mode passes `False` and gets the scene as written.

### Runtime API (`model.py`)

```python
JOINT_NAMES: tuple[str, ...]                        # the NAO's 26 names above, NAOqi order
TOUCH_ZONES: Mapping[str, str]                      # every robot's zone geom name -> ALMemory key (Touch zones)
Robot = Literal["nao", "pepper"]
ROBOTS: Mapping[Robot, RobotModel]                  # The robots
Variant = Literal["auto", "placeholder", "aldebaran"]

def robot_for_type(robot_type: str | None) -> Robot | None    # RobotConfig/Body/Type -> robot
def resolve_variant(variant: Variant = "auto", robot: Robot = "nao") -> Literal["placeholder", "aldebaran"]
def load_world(scene: str | Path | None = None, variant: Variant = "auto", name: str | None = None, *, robot: Robot = "nao", props: bool = False) -> mujoco.MjModel

TOUCH_SENSORS: Mapping[str, str]                    # zone geom name -> sensor name, "Head/Touch/Front"
TOUCH_MARGIN: float                                 # 0.005 m around a zone's shape

def touch_zone_at(model: mujoco.MjModel, data: mujoco.MjData, body: int, point: Sequence[float] | np.ndarray) -> str | None

@dataclass(frozen=True)
class NaoPose:
    angles: Mapping[str, float]                     # joint name -> rad (LHand/RHand: 0..1)
    torso_pos: tuple[float, float, float]           # m, world frame
    torso_quat: tuple[float, float, float, float]   # w, x, y, z

    @classmethod
    def from_naoqi(cls, names, angles, torso_transform) -> NaoPose   # transform: 16 floats, row-major 4x4

class PoseWriter:
    def __init__(self, model: mujoco.MjModel): ...  # resolves joint -> qpos address once
    def apply(self, data: mujoco.MjData, pose: NaoPose) -> None     # writes qpos, finger couplings, runs mj_kinematics + mj_camlight
```

- `resolve_variant("auto", robot)` returns `"aldebaran"` when [meshes.md](meshes.md) reports that robot's meshes installed and accepted, and `"placeholder"` otherwise. Asking for `"aldebaran"` when they are missing raises an error that names the robot and `naoqi-viewer fetch-meshes --robot <robot>`.
- `load_world` loads the robot's model as an `MjSpec`. For `"aldebaran"` it swaps the visuals ([meshes.md](meshes.md)), then attaches the robot into the scene and compiles. `name`, when given, becomes the compiled model's name, which MuJoCo's viewer shows as its window title ([viewer.md](viewer.md)).
- `PoseWriter.apply` runs `mj_camlight` after `mj_kinematics`, because `mj_kinematics` doesn't pose the cameras and the head-camera renders need them.
- `PoseWriter.apply` ignores names the model doesn't know (logged once) and leaves joints missing from the pose unchanged. Values outside a joint's range are written as given: the viewer shows what NAOqi reports.

### Tests

`tests/test_model.py` checks each committed model against its vendored URDF, so a hand edit can't silently break the kinematics: the joint names and order, each joint's axis, range and parent-to-child frame, and the camera and effector frames (with the deviations recorded above). The touch zone and camera tests below run on both robots. Forward kinematics as a whole is validated against NAOqi by [check_model.md](check_model.md), for the NAO on NAOqi 2.1 and for the Pepper on naoqi-sim's 2.5.

## Open questions

1. **Effector offsets**: the exact NAOqi end-effector points (hand and foot effectors are offset from the wrist and ankle frames). These come from the URDF frames where they match, otherwise from the NAOqi documentation. `check-model` validates them. Against NAOqi 2.1 every effector now matches within 0.03 mm and 0.03°. NAOqi 2.8 is still to check.
2. **Left and right on the hands**: following the URDF's sensor frames, a hand's `Left` sensor is on its robot-left side (+y) and `Right` on its robot-right side, for both hands. Touching a real NAO's hands would confirm NAOqi names them so.
3. **NAO V6**: v1 is V5 geometry. Whether V6 (NAOqi 2.8) needs its own URDF and camera field of view is open.
4. **Pepper MP and B2C**: the URDF is an MP Pepper's, the sim a B2C's, and `check-model` passes against the B2C. Whether an MP Pepper (body 1.0.0) differs, and whether a real Pepper agrees with the sim, is unchecked: no real Pepper is at hand.
5. **A Pepper's depth and stereo cameras**: not in the model until a caller needs their renders.
