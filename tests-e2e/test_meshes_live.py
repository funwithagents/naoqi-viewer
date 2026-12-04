"""Aldebaran's meshes, from a real `naoqi-viewer fetch-meshes` install, loaded and rendered.

Needs no NAOqi: it skips when the meshes aren't installed (fails with
NAOQI_VIEWER_REQUIRE_MESHES set, as CI's meshes job does).
"""

import os

import mujoco
import numpy as np
import pytest
from support import require_meshes

from naoqi_viewer import meshes
from naoqi_viewer.config import Robot
from naoqi_viewer.model import ROBOTS, NaoPose, PoseWriter, load_world

# Each robot standing, arms down, seen from the front: torso height, camera look-at and distance.
STANDING: dict[Robot, tuple[float, float, float]] = {
    "nao": (0.3332, 0.3, 1.0),
    "pepper": (0.82, 0.7, 2.0),
}
robots = pytest.mark.parametrize("robot", list(ROBOTS))


def render(model: mujoco.MjModel, robot: Robot = "nao") -> np.ndarray:
    """The robot seen from the front and a little above, 320×240."""
    height, lookat, distance = STANDING[robot]
    data = mujoco.MjData(model)
    pose = NaoPose(
        angles={
            "LShoulderPitch": 1.4,
            "RShoulderPitch": 1.4,
            "LHand": 0.5,
            "RHand": 0.5,
        },
        torso_pos=(0.0, 0.0, height),
        torso_quat=(1.0, 0.0, 0.0, 0.0),
    )
    PoseWriter(model).apply(data, pose)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.0, 0.0, lookat)
    camera.distance, camera.azimuth, camera.elevation = distance, 180.0, -15.0
    try:
        renderer = mujoco.Renderer(model, 240, 320)
    except Exception as exc:  # noqa: BLE001
        if os.environ.get("NAOQI_VIEWER_REQUIRE_OFFSCREEN_GL"):
            pytest.fail(f"offscreen OpenGL is required on this run: {exc}")
        pytest.skip(f"no OpenGL for offscreen rendering here: {exc}")
    try:
        renderer.update_scene(data, camera)
        return renderer.render().copy()
    finally:
        renderer.close()


@robots
def test_every_table_body_carries_an_aldebaran_mesh(robot: Robot):
    require_meshes(robot)
    model = load_world(variant="aldebaran", robot=robot)
    bodies = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g])
        for g in range(model.ngeom)
        if model.geom_group[g] == 1 and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
    }
    assert bodies == {v.body for v in meshes.visual_table(robot)}


@robots
def test_the_meshes_render_and_differ_from_the_placeholder(robot: Robot):
    require_meshes(robot)
    aldebaran = render(load_world(variant="aldebaran", robot=robot), robot)
    placeholder = render(load_world(variant="placeholder", robot=robot), robot)
    assert aldebaran.std() > 10  # not blank
    changed = np.abs(aldebaran.astype(int) - placeholder.astype(int)).sum(axis=2) > 30
    assert changed.mean() > 0.02


def test_the_robot_colour_paints_the_real_atlas():
    require_meshes("nao")  # a NAO's coloured parts: a Pepper is white
    model = load_world(variant="aldebaran")
    painter = meshes.ShellPainter.find(model)
    assert painter is not None, "the atlas's coloured-part swatch was not found"
    red = np.array(meshes.SHELL_RGB["red"])

    def near_red(image: np.ndarray) -> float:
        return float((np.abs(image.astype(int) - red).sum(axis=2) < 90).mean())

    painter.paint("blue")
    blue = render(model)
    painter.paint("red")
    painted = render(model)
    # The coloured parts (head, chest, shoulders, feet) cover a fair part of the robot.
    assert near_red(blue) < 0.002
    assert near_red(painted) > 0.01


@robots
def test_every_touch_zone_sits_on_its_mesh(robot: Robot):
    require_meshes(robot)
    model = load_world(variant="aldebaran", robot=robot)
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    visuals = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    hit = np.zeros(1, dtype=np.int32)
    for name in ROBOTS[robot].touch_zones:
        zone = model.geom(name).id
        rotation = data.geom_xmat[zone].reshape(3, 3)
        box = model.geom_type[zone] == mujoco.mjtGeom.mjGEOM_BOX
        normal = rotation[:, 0] if box else rotation[:, 2]
        start = data.geom_xpos[zone] + 0.05 * normal
        distance = mujoco.mj_ray(model, data, start, -normal, visuals, 1, -1, hit)
        assert hit[0] >= 0 and model.geom_bodyid[hit[0]] == model.geom_bodyid[zone], (
            name
        )
        assert abs(distance - 0.05) < 0.001, (name, distance)
