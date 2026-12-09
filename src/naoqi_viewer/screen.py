"""The robot's screen: a Pepper's tablet showing the pictures its caller sends (specs/screen.md).

In sim mode the caller owns the tablet (naoqi-sim's, a browser of its own) and sends its pictures;
the viewer paints the newest on the model's `tablet_display` geom, whose texture the window uploads
again when it changes. A real robot's tablet offers no picture to NAOqi clients, so mirror mode
has none.
"""

import threading

import mujoco
import numpy as np

DISPLAY_GEOM = "tablet_display"
SCREEN_TEXTURE = "tablet_screen"
_REACH = (
    0.05  # how far in front of the display the fit looks for its tablet's surface, m
)
_GAP = 0.0003  # between the display and that surface, so neither shows through the other, m
MAX_SIDE = 4096  # the largest picture accepted, either side


def _scaled(image: np.ndarray, size: tuple[int, int]) -> np.ndarray:
    """`image` at `size` (width, height) by nearest neighbour, as the camera pictures are
    (cameras.resample_nearest; not imported, as model.py imports this module)."""
    width, height = size
    source_height, source_width = image.shape[:2]
    if (source_width, source_height) == (width, height):
        return np.array(image, order="C")
    rows = np.rint(np.arange(height) * (source_height - 1) / max(height - 1, 1)).astype(
        int
    )
    cols = np.rint(np.arange(width) * (source_width - 1) / max(width - 1, 1)).astype(
        int
    )
    return np.ascontiguousarray(image[rows[:, None], cols])


class Screen:
    """The texture of the robot's screen: `set()` from any thread keeps the newest picture,
    `paint()` on the render loop's thread writes it into the model, once."""

    def __init__(self, model: mujoco.MjModel, texture: int) -> None:
        self._model = model
        self.texture_id = texture
        self.size = (int(model.tex_width[texture]), int(model.tex_height[texture]))
        self.version = 0  # pictures painted
        self._lock = threading.Lock()
        self._pending: np.ndarray | None = None

    @classmethod
    def find(cls, model: mujoco.MjModel) -> "Screen | None":
        """The model's screen, or None for a robot without one (a NAO)."""
        texture = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, SCREEN_TEXTURE)
        if texture < 0 or int(model.tex_nchannel[texture]) < 3:
            return None
        return cls(model, texture)

    def set(self, image: np.ndarray) -> None:
        """The screen's next picture, RGB (height, width, 3) uint8, row 0 at the top, scaled to
        the texture. Replaces a picture not painted yet."""
        if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
            raise ValueError(
                f"a screen picture is (height, width, 3) uint8, not {image.shape}"
            )
        height, width = image.shape[:2]
        if not (0 < width <= MAX_SIDE and 0 < height <= MAX_SIDE):
            raise ValueError(f"bad picture size {width}x{height}")
        scaled = _scaled(image, self.size)
        with self._lock:
            self._pending = scaled

    def paint(self) -> bool:
        """Write the newest picture into the model's texture; True when one was written, which
        the window must then upload."""
        with self._lock:
            image, self._pending = self._pending, None
        if image is None:
            return False
        width, height = self.size
        channels = int(self._model.tex_nchannel[self.texture_id])
        start = int(self._model.tex_adr[self.texture_id])
        pixels = self._model.tex_data[
            start : start + width * height * channels
        ].reshape(height, width, channels)
        pixels[..., :3] = image
        self.version += 1
        return True


def fit_display(model: mujoco.MjModel) -> None:
    """Lay the tablet's display of a compiled model on its tablet's screen, in memory: rays
    from in front of it, across its face, find the surface of its body's visuals (group 1)
    behind it, the placeholder's screen or Aldebaran's mesh; the display takes the plane they
    fit (its tilt, not its turn about its normal) and sits just in front of it. A model without
    a display, or whose display finds too little surface, stays as it is."""
    display = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, DISPLAY_GEOM)
    if display < 0:
        return
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    body = model.geom_bodyid[display]
    rotation = data.geom_xmat[display].reshape(3, 3).copy()
    normal = rotation[:, 0]  # the box's thin axis: the screen faces it
    half = model.geom_size[display]
    centre = data.geom_xpos[display].copy()
    hit = np.zeros(1, dtype=np.int32)
    groups = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    found = []
    grid = np.linspace(-1.0, 1.0, 9)
    for u in grid:
        for v in grid:
            start = centre + u * half[1] * rotation[:, 1] + v * half[2] * rotation[:, 2]
            start = start + _REACH * normal
            distance = mujoco.mj_ray(model, data, start, -normal, groups, 1, -1, hit)
            if distance >= 0 and model.geom_bodyid[hit[0]] == body:
                found.append(start - distance * normal)
    if len(found) < 12:
        return
    points = np.array(found)
    middle = points.mean(axis=0)
    _, _, axes = np.linalg.svd(points - middle)
    fitted = axes[2] * np.sign(axes[2] @ normal)
    # the surface's bulges stay behind the display: its back on the foremost of them
    ahead = float(((points - middle) @ fitted).max())
    position = middle + (ahead + half[0] + _GAP) * fitted
    new_rotation = _turn(normal, fitted) @ rotation
    body_rotation = data.xmat[body].reshape(3, 3)
    model.geom_pos[display] = body_rotation.T @ (position - data.xpos[body])
    mujoco.mju_mat2Quat(
        model.geom_quat[display], (body_rotation.T @ new_rotation).flatten()
    )


def _turn(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The smallest rotation taking unit vector `a` to unit vector `b`."""
    axis = np.cross(a, b)
    sine, cosine = float(np.linalg.norm(axis)), float(a @ b)
    if sine < 1e-9:
        return np.eye(3)
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, axis / sine, np.arctan2(sine, cosine))
    matrix = np.zeros(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)
