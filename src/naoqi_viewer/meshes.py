"""Aldebaran's robot meshes: the license-gated fetch of naoqi-meshes' archives, and loading them.

The meshes are CC BY-NC-ND 4.0 and never ship with naoqi-viewer. funwithagents/naoqi-meshes
publishes them converted to OBJ and PNG, one encrypted zip per robot, that `fetch` unlocks only
after the user has typed `yes` twice: once to read the license, once to accept it. Everything
lands in the user data directory, never in the tree.
"""

import hashlib
import importlib.metadata
import json
import os
import shutil
import tempfile
import textwrap
import urllib.request
import zipfile
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path, PurePosixPath
from typing import Any, Literal, TextIO

import mujoco
import numpy as np
import platformdirs

from naoqi_viewer.config import ROBOT_NAMES, ROBOTS, Robot

# The pinned naoqi-meshes release (tag r<N>): one archive per robot's mesh set. Releases are
# immutable: a new one reaches users only by bumping these pins. r2 has both robots' meshes (r1,
# the NAO's only).
RELEASE: str | None = "r2"
MESH_SETS: Mapping[Robot, str] = {"nao": "V40", "pepper": "pepper-1.0"}
ARCHIVE_SHA256: dict[Robot, str | None] = {
    "nao": "a28a1efddf94ba80b0d46519a5cdf64cfb30283db8b61913fb950e6f8dbc8366",
    "pepper": "20e6c515b8faecc22c809d56d409fad6c87110d0906d67b2ab5e77333620d7bc",
}
# The CC BY-NC-ND 4.0 text, byte for byte ros-naoqi/nao_meshes's and ros-naoqi/pepper_meshes's.
LICENSE_SHA256 = "993af1e3328c63ad28770c756d6133fcf2f76d5e48c4a0bf6720057b3d872310"
# A gate, not a secret: the archive is opened only after the user's typed `yes`.
_PASSWORD = b"naoqi-meshes:cc-by-nc-nd-4.0:accepted"
_REPOSITORY = "https://github.com/funwithagents/naoqi-meshes"
MANIFEST_FORMAT = 1

_MODELS_DIR = Path(__file__).parent / "models"
_DOWNLOAD_TIMEOUT_S = 60
PROMPT_CONTINUE = "Type yes to continue to the license, or anything else to cancel: "
PROMPT_ACCEPT = "Type yes to accept and download them, or anything else to cancel: "
_LICENSE_WIDTH = 100  # columns at most, however wide the terminal
_NOT_ACCEPTED = (
    "license not accepted; nothing was downloaded. "
    "naoqi-viewer keeps drawing its own robot shapes"
)


class MeshesError(Exception):
    """fetch-meshes could not complete: refused, not accepted, or a failed check."""


@dataclass(frozen=True)
class Visual:
    """One entry of a robot's Aldebaran visual table: a URDF visual mesh and where it sits."""

    body: str
    mesh: (
        str  # path under the installer's meshes/, the manifest key (V40/HeadPitch.dae)
    )
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float]  # w, x, y, z
    scale: tuple[float, float, float]


def visual_class(robot: Robot) -> str:
    """The default class of a robot's placeholder visuals, which the meshes replace."""
    return f"{robot}_visual"


def visual_table(robot: Robot = "nao") -> list[Visual]:
    """A robot's committed table of Aldebaran visuals, in its URDF's link order."""
    path = _MODELS_DIR / f"{robot}_visuals.json"
    entries = json.loads(path.read_text(encoding="utf-8"))
    return [
        Visual(
            body=e["body"],
            mesh=e["mesh"],
            pos=tuple(e["pos"]),
            quat=tuple(e["quat"]),
            scale=tuple(e["scale"]),
        )
        for e in entries
    ]


def data_dir() -> Path:
    """Where every robot's meshes are installed: <user data dir>/meshes."""
    return Path(platformdirs.user_data_dir("naoqi-viewer")) / "meshes"


def archive_name(robot: Robot, release: str) -> str:
    """The archive's stem, which is also its top folder: naoqi-meshes-V40-r1."""
    return f"naoqi-meshes-{MESH_SETS[robot]}-{release}"


def install_dir(robot: Robot, release: str) -> Path:
    """Where a robot's meshes of a release are installed: <user data dir>/meshes/V40-r1."""
    return data_dir() / f"{MESH_SETS[robot]}-{release}"


def archive_url(robot: Robot, release: str) -> str:
    return (
        f"{_REPOSITORY}/releases/download/{release}/{archive_name(robot, release)}.zip"
    )


def license_url(release: str) -> str:
    return f"{_REPOSITORY}/releases/download/{release}/LICENSE"


def published(robot: Robot) -> bool:
    """Whether the pinned release has an archive of this robot's meshes."""
    return RELEASE is not None and ARCHIVE_SHA256[robot] is not None


def load_manifest(directory: Path, robot: Robot = "nao") -> dict[str, Any]:
    """Read and check an unlocked archive's manifest.json; raises MeshesError."""
    try:
        manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MeshesError(f"unreadable manifest in {directory}: {exc}") from None
    if manifest.get("format") != MANIFEST_FORMAT:
        raise MeshesError(
            f"manifest format {manifest.get('format')!r} is not {MANIFEST_FORMAT}; "
            "this naoqi-viewer can't read that naoqi-meshes release"
        )
    missing = sorted({v.mesh for v in visual_table(robot)} - set(manifest["meshes"]))
    if missing:
        raise MeshesError(f"the archive lacks meshes: {', '.join(missing)}")
    for parts in manifest["meshes"].values():
        for part in parts:
            if (part.get("texture") is None) == (part.get("rgba") is None):
                raise MeshesError(
                    f"part {part.get('obj')!r} needs exactly one of texture and rgba"
                )
    return manifest


def _manifest_files(manifest: dict[str, Any]) -> set[str]:
    files: set[str] = set()
    for parts in manifest["meshes"].values():
        for part in parts:
            files.add(part["obj"])
            if part.get("texture"):
                files.add(part["texture"])
    return files


def installed(robot: Robot = "nao", release: str | None = None) -> Path | None:
    """The install directory of a robot's meshes from `release` (default: the pinned one) when
    complete, else None."""
    release = release or RELEASE
    if release is None:
        return None
    directory = install_dir(robot, release)
    try:
        json.loads((directory / "ACCEPTANCE.json").read_text(encoding="utf-8"))
        manifest = load_manifest(directory, robot)
    except (OSError, ValueError, MeshesError):
        return None
    if not all((directory / f).is_file() for f in _manifest_files(manifest)):
        return None
    return directory


def remove(robot: Robot | None = None) -> list[Path]:
    """Delete installed meshes, every release: one robot's, or every robot's (the whole meshes
    directory). Returns what was removed, empty when nothing was installed."""
    root = data_dir()
    if robot is None:
        if not root.exists():
            return []
        shutil.rmtree(root)
        return [root]
    removed = sorted(root.glob(f"{MESH_SETS[robot]}-r*")) if root.exists() else []
    for directory in removed:
        shutil.rmtree(directory)
    return removed


def _download(url: str) -> bytes:
    try:
        with urllib.request.urlopen(url, timeout=_DOWNLOAD_TIMEOUT_S) as response:
            return response.read()
    except OSError as exc:
        raise MeshesError(f"download failed: {url}: {exc}") from None


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _names(robots: Iterable[Robot]) -> str:
    """ "NAO", "NAO and Pepper"."""
    names = [ROBOT_NAMES[r] for r in robots]
    return " and ".join([", ".join(names[:-1]), names[-1]] if len(names) > 1 else names)


def _explanation(robots: list[Robot], release: str) -> str:
    """Step 1: what this is, with no license text."""
    width = max(len(ROBOT_NAMES[r]) for r in robots)
    rows = [
        f"{ROBOT_NAMES[r]:<{width}}  naoqi-meshes {MESH_SETS[r]} {release}"
        for r in robots
    ]
    rows[0] += f"     from {_REPOSITORY.removeprefix('https://')}"
    downloads = ("\n" + " " * 16).join(rows)
    return (
        "Aldebaran's robot meshes (optional)\n"
        "\n"
        "naoqi-viewer draws its own simple robot shapes. These optional meshes replace them with\n"
        "Aldebaran's real look. naoqi-viewer works fully without them.\n"
        "\n"
        f"  To download:  {downloads}\n"
        f"  Install to:   {data_dir()}\n"
        "\n"
        "The meshes are Aldebaran's work. They are not covered by naoqi-viewer's Apache-2.0\n"
        "license, but by their own: Creative Commons BY-NC-ND 4.0. In short:\n"
        "  ✓ use the meshes on your own machine, for non-commercial purposes only\n"
        "  ✗ not use them commercially\n"
        "  ✗ not share modified versions or files made from them\n"
        "  ✓ credit Aldebaran (the viewer shows the credit whenever the meshes are drawn)\n"
        "\n"
        "To install them you must read and accept that license. Next, its full text is shown,\n"
        "and you will be asked to accept it.\n"
        "\n"
    )


def wrap_license(text: str, width: int) -> str:
    """The license for display: each line wrapped to `width`, its indent kept on the lines it
    wraps onto. The text itself, which the hash pins, is not changed."""
    lines: list[str] = []
    for line in text.splitlines():
        indent = line[: len(line) - len(line.lstrip())]
        if len(line) <= width or not line.strip():
            lines.append(line.rstrip())
            continue
        lines += textwrap.wrap(
            line.strip(),
            width=width,
            initial_indent=indent,
            subsequent_indent=indent,
            break_on_hyphens=False,
        )
    return "\n".join(lines)


def _license_screen(text: str, width: int) -> str:
    title = (
        "──── Aldebaran's license for the meshes (CC BY-NC-ND 4.0), as published ────"
    )
    return f"{title}\n\n{wrap_license(text, width).strip()}\n\n──── End of license ────\n\n"


def _ask(stdin: TextIO, stdout: TextIO, prompt: str) -> None:
    """One typed `yes`, in full: anything else (EOF included) cancels."""
    stdout.write(prompt)
    stdout.flush()
    if stdin.readline().strip() != "yes":
        raise MeshesError(_NOT_ACCEPTED)


def _terminal_width() -> int:
    return min(shutil.get_terminal_size((_LICENSE_WIDTH, 24)).columns, _LICENSE_WIDTH)


def _unlock(data: bytes, top: str, into: Path) -> None:
    """Extract the archive's top folder (naoqi-meshes-V40-r1/) into `into`, refusing escapes."""
    root = PurePosixPath(top)
    target = into.resolve()
    with tempfile.TemporaryFile() as raw:
        raw.write(data)
        raw.seek(0)
        try:
            archive = zipfile.ZipFile(raw)
        except zipfile.BadZipFile as exc:
            raise MeshesError(f"not a zip archive: {exc}") from None
        with archive:
            for info in archive.infolist():
                name = PurePosixPath(info.filename)
                if name.parts[:1] != root.parts or ".." in name.parts:
                    raise MeshesError(f"unexpected archive entry {info.filename!r}")
                relative = name.relative_to(root)
                path = (target / relative).resolve()
                if not path.is_relative_to(target):
                    raise MeshesError(f"unexpected archive entry {info.filename!r}")
                if info.is_dir():
                    path.mkdir(parents=True, exist_ok=True)
                    continue
                path.parent.mkdir(parents=True, exist_ok=True)
                try:
                    with (
                        archive.open(info, pwd=_PASSWORD) as src,
                        path.open("wb") as dst,
                    ):
                        shutil.copyfileobj(src, dst)
                except RuntimeError as exc:  # a wrong password
                    raise MeshesError(f"cannot unlock the archive: {exc}") from None


def _install(robot: Robot, release: str, archive: Path | None) -> Path:
    """Download (or read), check, unlock and record one robot's archive, then move it into
    place and remove that mesh set's installs from other releases."""
    expected = ARCHIVE_SHA256[robot]
    assert expected is not None  # fetch only installs published robots
    url = archive_url(robot, release)
    data = archive.read_bytes() if archive else _download(url)
    archive_sha256 = _sha256(data)
    if archive_sha256 != expected:
        raise MeshesError(
            f"the {ROBOT_NAMES[robot]} mesh archive doesn't match the pinned SHA-256"
        )
    root = data_dir()
    root.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=f".{MESH_SETS[robot]}-{release}-", dir=root))
    try:
        _unlock(data, archive_name(robot, release), staging)
        load_manifest(staging, robot)
        accepted = {
            "accepted_at": datetime.now(UTC).isoformat(timespec="seconds"),
            "release": release,
            "mesh_set": MESH_SETS[robot],
            "license_sha256": LICENSE_SHA256,
            "archive_sha256": archive_sha256,
            "naoqi_viewer_version": importlib.metadata.version("naoqi-viewer"),
        }
        (staging / "ACCEPTANCE.json").write_text(
            json.dumps(accepted, indent=2) + "\n", encoding="utf-8"
        )
        final = install_dir(robot, release)
        if final.exists():
            shutil.rmtree(final)
        os.replace(staging, final)
    finally:
        if staging.exists():
            shutil.rmtree(staging)
    for old in root.glob(f"{MESH_SETS[robot]}-r*"):
        if old != final and old.is_dir():
            shutil.rmtree(old)
    return final


def fetch(
    *,
    robots: Iterable[Robot] | None = None,
    archive: Path | None = None,
    force: bool = False,
    stdin: TextIO,
    stdout: TextIO,
) -> dict[Robot, Path]:
    """Run fetch-meshes: the two typed `yes`, then each robot's download and unlock.

    `robots` defaults to every robot. A robot already installed is left out unless `force`, a
    robot whose archive isn't published is left out with a line. Returns each robot's install
    directory, those already there included.
    """
    release = RELEASE
    if release is None:
        raise MeshesError(
            "no naoqi-meshes release is pinned in this naoqi-viewer yet; the meshes can't be fetched"
        )
    wanted = list(ROBOTS if robots is None else dict.fromkeys(robots))
    if archive is not None and len(wanted) != 1:
        raise MeshesError(
            "--archive needs --robot: an archive holds one robot's meshes"
        )
    results: dict[Robot, Path] = {}
    to_fetch: list[Robot] = []
    for robot in wanted:
        name = ROBOT_NAMES[robot]
        if not published(robot):
            stdout.write(
                f"No {name} meshes are published for this naoqi-viewer yet "
                f"(naoqi-meshes {release}).\n"
            )
            continue
        present = installed(robot, release)
        if present is not None and not force:
            stdout.write(
                f"Aldebaran's {name} meshes are already installed in {present}\n"
            )
            results[robot] = present
            continue
        to_fetch.append(robot)
    if not to_fetch:
        return results
    if not stdin.isatty():
        raise MeshesError(
            "fetch-meshes needs an interactive terminal: the license must be accepted by typing yes"
        )

    stdout.write("\n" + _explanation(to_fetch, release))
    _ask(stdin, stdout, PROMPT_CONTINUE)
    license_text = _download(license_url(release))
    if _sha256(license_text) != LICENSE_SHA256:
        raise MeshesError(
            f"the license text at {license_url(release)} doesn't match the pinned SHA-256"
        )
    text = license_text.decode("utf-8", errors="replace")
    stdout.write("\n" + _license_screen(text, _terminal_width()))
    stdout.write(
        f"Do you accept this license (CC BY-NC-ND 4.0) for Aldebaran's "
        f"{_names(to_fetch)} meshes?\n"
    )
    _ask(stdin, stdout, PROMPT_ACCEPT)

    failures: list[str] = []
    for robot in to_fetch:
        name = ROBOT_NAMES[robot]
        try:
            results[robot] = _install(robot, release, archive)
        except MeshesError as exc:
            failures.append(f"{name}: {exc}")
            continue
        stdout.write(f"Installed Aldebaran's {name} meshes in {results[robot]}\n")
    if failures:
        raise MeshesError("; ".join(failures))
    return results


def apply_visuals(spec: mujoco.MjSpec, directory: Path, robot: Robot = "nao") -> None:
    """Swap a robot's placeholder visuals in its model spec for its installed Aldebaran meshes."""
    manifest = load_manifest(directory, robot)
    textures: set[str] = (
        set()
    )  # one texture per PNG: every textured part of the NAO's shares the atlas
    placeholder = visual_class(robot)
    for geom in [g for g in spec.geoms if g.classname.name == placeholder]:
        spec.delete(geom)
    default = spec.find_default(placeholder)
    for visual in visual_table(robot):
        body = spec.body(visual.body)
        for index, part in enumerate(manifest["meshes"][visual.mesh]):
            name = f"aldebaran_{visual.body}_{index}"
            mesh = spec.add_mesh(
                name=name, file=str(directory / part["obj"]), scale=list(visual.scale)
            )
            # Visual only: the bodies' inertia comes from the robot's model, and a thin shell
            # needs no closed volume to compile.
            mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            material = spec.add_material(name=name)
            if part.get("texture"):
                texture = TEXTURE_PREFIX + PurePosixPath(part["texture"]).stem
                if texture not in textures:
                    spec.add_texture(
                        name=texture,
                        file=str(directory / part["texture"]),
                        type=mujoco.mjtTexture.mjTEXTURE_2D,
                    )
                    textures.add(texture)
                material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = texture
            else:
                material.rgba = list(part["rgba"])
            body.add_geom(
                default=default,
                name=name,
                type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname=name,
                material=name,
                pos=list(visual.pos),
                quat=list(visual.quat),
            )


# --- Touch zones on the meshes -------------------------------------------------------------

_ZONE_REACH = 0.05  # m: how far outside a zone the rays that look for the surface start
_ZONE_MAX_TILT = np.radians(
    45
)  # a fitted surface tilted more than this from the zone is ignored


def fit_touch_zones(model: mujoco.MjModel) -> None:
    """Move each touch zone of a compiled model (`touch_*`, group 4) onto the surface of its
    body's visuals (group 1) under it, in memory: along its own normal, tilted to the surface's
    (a box keeps its orientation). A zone whose body shows no surface there stays as it is."""
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    groups = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    hit = np.zeros(1, dtype=np.int32)

    def surface(
        zone: int, start: np.ndarray, direction: np.ndarray
    ) -> np.ndarray | None:
        distance = mujoco.mj_ray(model, data, start, direction, groups, 1, -1, hit)
        if distance < 0 or model.geom_bodyid[hit[0]] != model.geom_bodyid[zone]:
            return None
        return start + distance * direction

    for zone in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, zone) or ""
        if model.geom_group[zone] != 4 or not name.startswith("touch_"):
            continue
        rotation = data.geom_xmat[zone].reshape(3, 3).copy()
        size = model.geom_size[zone]
        box = model.geom_type[zone] == mujoco.mjtGeom.mjGEOM_BOX
        # The zone's normal and the two axes across it, with its half extents along them.
        if box:
            normal, across = (
                rotation[:, 0],
                ((rotation[:, 1], size[1]), (rotation[:, 2], size[2])),
            )
        else:
            normal, across = (
                rotation[:, 2],
                ((rotation[:, 0], size[0]), (rotation[:, 1], size[1])),
            )
        centre = data.geom_xpos[zone].copy()
        on_surface = surface(zone, centre + _ZONE_REACH * normal, -normal)
        if on_surface is None:
            continue
        new_rotation = rotation
        if not box:
            (t1, a1), (t2, a2) = across
            grid = np.linspace(-0.7, 0.7, 5)
            points = [
                surface(
                    zone,
                    centre + u * a1 * t1 + v * a2 * t2 + _ZONE_REACH * normal,
                    -normal,
                )
                for u in grid
                for v in grid
            ]
            found = np.array([p for p in points if p is not None])
            if len(found) >= 5:
                _, _, axes = np.linalg.svd(found - found.mean(axis=0))
                fitted = axes[2] * np.sign(axes[2] @ normal)
                if np.arccos(np.clip(fitted @ normal, -1.0, 1.0)) <= _ZONE_MAX_TILT:
                    new_rotation = _turn(normal, fitted) @ rotation
        body = model.geom_bodyid[zone]
        body_rotation = data.xmat[body].reshape(3, 3)
        model.geom_pos[zone] = body_rotation.T @ (on_surface - data.xpos[body])
        mujoco.mju_mat2Quat(
            model.geom_quat[zone], (body_rotation.T @ new_rotation).flatten()
        )


def _turn(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """The smallest rotation taking unit vector `a` to unit vector `b`."""
    quat = np.zeros(4)
    axis = np.cross(a, b)
    sine, cosine = np.linalg.norm(axis), float(a @ b)
    if sine < 1e-9:
        return np.eye(3)
    mujoco.mju_axisAngle2Quat(quat, axis / sine, np.arctan2(sine, cosine))
    matrix = np.zeros(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


# --- Shell colour ------------------------------------------------------------------------

TEXTURE_PREFIX = "aldebaran_texture_"

ShellColor = Literal["red", "orange", "blue", "light-blue", "grey", "light-grey"]

# Matched to the real shells: Pantone 021 C (an orange V4's Orange021C); a light blue V4's teal,
# from Pantone 326 C but deeper and a little bluer than its sRGB value, which reads green and pale
# on screen; and by eye to photographs a V5's metallic red and blue (deeper than the
# Pantone 185 C its RedP185C names, printed flat) and a V6's metallic dark grey (a shade lighter
# than the atlas's structure grey, so the parts stay readable). Light grey is a neutral colour no
# NAO was sold in.
SHELL_RGB: dict[ShellColor, tuple[int, int, int]] = {
    "red": (165, 22, 42),
    "orange": (254, 80, 0),
    "blue": (38, 64, 128),
    "light-blue": (0, 145, 170),
    "grey": (94, 98, 104),
    "light-grey": (185, 188, 192),
}

# A colour name is read by the first of these words found in it, letters only, case ignored:
# Orange021C, LightBlue, RedP185C, Blue, Grey (the names naoqi-sim publishes), and any other.
_COLOR_WORDS: tuple[tuple[str, ShellColor], ...] = (
    ("lightblue", "light-blue"),
    ("red", "red"),
    ("orange", "orange"),
    ("blue", "blue"),
    ("grey", "grey"),
    ("gray", "grey"),
)
_VERSION_COLORS: dict[str, ShellColor] = {"4": "orange", "5": "blue", "6": "grey"}

# r1's atlas: the "Colored part" swatch is this blue, in the upper half; the eyes' swatch is the
# same blue, in the lower half.
_SWATCH_RGB = (8, 38, 224)
# The eyes, whatever the shell: a neutral grey, so no robot's eyes look lit in a colour of r1's.
EYE_RGB = (150, 152, 156)


def shell_color(color: str | None, version: str | None) -> ShellColor:
    """The colour of the robot's shell: the one it names (by the first colour word in the name),
    else its version's usual one (V4 orange, V5 blue, V6 grey), else light grey."""
    if color is not None:
        name = "".join(c for c in color.lower() if c.isalpha())
        found = [
            (name.find(word), i)
            for i, (word, _) in enumerate(_COLOR_WORDS)
            if word in name
        ]
        if found:
            return _COLOR_WORDS[min(found)[1]][1]
    if version is not None:
        major = version.strip().split(".")[0]
        if major in _VERSION_COLORS:
            return _VERSION_COLORS[major]
    return "light-grey"


class ShellPainter:
    """Paints the Aldebaran atlas's coloured-part swatch of a compiled model, in memory, and its
    eyes' swatch grey.

    `find` locates the swatches before anything is painted, since painted pixels lose their
    colour.
    After a `paint` that changed something, the textures in `texture_ids` must be uploaded again
    to every OpenGL context that holds them; `version` counts those changes.
    """

    def __init__(
        self, model: mujoco.MjModel, swatches: dict[int, tuple[np.ndarray, np.ndarray]]
    ) -> None:
        self._model = model
        # texture id -> masks of the coloured part's and the eyes' pixels
        self._swatches = swatches
        self.texture_ids: tuple[int, ...] = tuple(swatches)
        self.color: ShellColor | None = None
        self.version = 0

    @classmethod
    def find(cls, model: mujoco.MjModel) -> "ShellPainter | None":
        """The painter of `model`'s Aldebaran atlas, or None when it has no swatch to paint
        (placeholder visuals, or an atlas laid out otherwise)."""
        swatches: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        for texture in range(model.ntex):
            if not model.texture(texture).name.startswith(TEXTURE_PREFIX):
                continue
            if model.tex_nchannel[texture] < 3:
                continue
            pixels = _texture_pixels(model, texture)
            blue = np.all(pixels[:, :, :3] == _SWATCH_RGB, axis=2)
            upper = np.zeros_like(blue)
            upper[: blue.shape[0] // 2] = True
            if (blue & upper).any():
                swatches[texture] = (blue & upper, blue & ~upper)
        return cls(model, swatches) if swatches else None

    def paint(self, color: ShellColor) -> bool:
        """Paint the coloured part `color`, and the eyes grey; False (and nothing done) when the
        part already is `color`."""
        if color == self.color:
            return False
        for texture, (part, eyes) in self._swatches.items():
            pixels = _texture_pixels(self._model, texture)
            pixels[part, :3] = SHELL_RGB[color]
            pixels[eyes, :3] = EYE_RGB
        self.color = color
        self.version += 1
        return True


def _texture_pixels(model: mujoco.MjModel, texture: int) -> np.ndarray:
    """A writable (height, width, channels) view of a texture in `model.tex_data`, row 0 at the
    top of the image as its PNG is drawn."""
    height = int(model.tex_height[texture])
    width = int(model.tex_width[texture])
    channels = int(model.tex_nchannel[texture])
    start = int(model.tex_adr[texture])
    return model.tex_data[start : start + height * width * channels].reshape(
        height, width, channels
    )
