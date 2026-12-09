"""A Pepper's tablet in the window (specs/screen.md): the screen's texture painted with the
caller's pictures, and the display laid on either visual's tablet."""

import os

import mujoco
import numpy as np
import pytest

from naoqi_viewer.model import ROBOTS, load_world
from naoqi_viewer.screen import DISPLAY_GEOM, Screen, fit_display


def texture(model: mujoco.MjModel, screen: Screen) -> np.ndarray:
    width, height = screen.size
    start = int(model.tex_adr[screen.texture_id])
    return model.tex_data[start : start + width * height * 3].reshape(height, width, 3)


def test_only_a_pepper_has_a_screen():
    assert Screen.find(load_world("empty", "placeholder", robot="nao")) is None
    screen = Screen.find(load_world("empty", "placeholder", robot="pepper"))
    assert screen is not None and screen.size == (640, 400)


def test_the_newest_picture_is_painted_once_scaled_row_0_at_the_top():
    model = load_world("empty", "placeholder", robot="pepper")
    screen = Screen.find(model)
    assert screen is not None
    first = np.full((800, 1280, 3), 50, np.uint8)
    second = np.zeros((80, 128, 3), np.uint8)  # any size: scaled to the texture
    second[:40] = (255, 0, 0)  # its top half red
    screen.set(first)
    screen.set(second)  # replaces the one not painted yet
    assert screen.paint() and screen.version == 1
    pixels = texture(model, screen)
    assert pixels[10, 320].tolist() == [255, 0, 0] and pixels[390, 320].tolist() == [
        0,
        0,
        0,
    ]
    assert not screen.paint()  # nothing new: no upload
    with pytest.raises(ValueError):
        screen.set(np.zeros((8, 8), np.uint8))


def _rendered_centre(model: mujoco.MjModel) -> tuple[int, ...]:
    """The display's centre, seen from in front of the robot."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = data.geom_xpos[model.geom(DISPLAY_GEOM).id]
    camera.distance, camera.azimuth, camera.elevation = 0.6, 180, -25
    try:
        renderer = mujoco.Renderer(model, 240, 320)
    except Exception as exc:  # noqa: BLE001  (GL backends fail in many ways; all mean "can't render")
        # as test_viewer_process's no_offscreen_gl: skipped, or failed where CI requires it
        if os.environ.get("NAOQI_VIEWER_REQUIRE_OFFSCREEN_GL"):
            pytest.fail(f"offscreen OpenGL is required on this run: {exc}")
        pytest.skip(f"no offscreen OpenGL here: {exc}")
    with renderer:
        renderer.update_scene(data, camera=camera)
        return tuple(int(v) for v in renderer.render()[120, 160])


def test_the_display_lies_on_its_tablet_and_shows_the_picture():
    """Fitted at load onto the tablet the robot is drawn with: in front of it, nothing of it
    showing through, so a picture sent is what the window shows there."""
    model = load_world("empty", "placeholder", robot="pepper")
    screen = Screen.find(model)
    assert screen is not None
    screen.set(np.full((400, 640, 3), (0, 0, 255), np.uint8))
    screen.paint()
    red, green, blue = _rendered_centre(model)
    assert blue > 200 and red < 60 and green < 60


def test_the_display_follows_a_tablet_drawn_tilted_and_further_out():
    """Aldebaran's tablet is not the placeholder's: tilted more, further forward. The fit takes
    the surface it finds, wherever its tablet is drawn (here the placeholder's screen, moved)."""
    spec = mujoco.MjSpec.from_file(str(ROBOTS["pepper"].model_file))
    tilt = np.zeros(4)
    mujoco.mju_axisAngle2Quat(tilt, np.array([0.0, 1.0, 0.0]), -np.radians(40))
    for part in ("tablet", "tablet_screen"):  # the whole tablet, as one piece
        geom = spec.geom(part)
        geom.quat = tilt  # 40 degrees up, where the URDF's frame says 30
        geom.pos = geom.pos + np.array([0.004, 0.0, 0.0])
    model = spec.compile()
    fit_display(model)
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    display, face = model.geom(DISPLAY_GEOM).id, model.geom("tablet_screen").id
    display_normal = data.geom_xmat[display].reshape(3, 3)[:, 0]
    face_normal = data.geom_xmat[face].reshape(3, 3)[:, 0]
    assert display_normal @ face_normal == pytest.approx(1.0, abs=1e-6)
    # its back on the tablet's face, a fraction of a millimetre in front
    gap = (data.geom_xpos[display] - data.geom_xpos[face]) @ face_normal
    behind = gap - model.geom_size[display][0] - model.geom_size[face][0]
    assert 0 < behind < 0.001


def test_a_model_without_a_display_is_left_as_it_is():
    model = load_world("empty", "placeholder", robot="nao")
    before = model.geom_pos.copy()
    fit_display(model)
    np.testing.assert_array_equal(model.geom_pos, before)
