import io
import json
import math
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import mujoco
import numpy as np
import pytest
from mesh_archive import (
    LICENSE_TEXT,
    SKIN,
    FakeRelease,
    install_fake_release,
    write_release_tree,
    zip_encrypted,
)

from naoqi_viewer import meshes
from naoqi_viewer.config import Robot
from naoqi_viewer.model import ROBOTS, NaoPose, PoseWriter

REPO = Path(__file__).resolve().parent.parent
URDFS: dict[Robot, tuple[Path, str]] = {
    "nao": (REPO / "third_party" / "nao_description" / "nao.urdf", "nao_meshes"),
    "pepper": (
        REPO / "third_party" / "pepper_description" / "pepper.urdf",
        "pepper_meshes",
    ),
}
NAO_XML = ROBOTS["nao"].model_file
TWO_YES = "yes\nyes\n"


class Terminal(io.StringIO):
    """A stdin that says it is a terminal, with the user's typed lines."""

    def isatty(self) -> bool:
        return True


class Untypeable(io.StringIO):
    """A terminal stdin that fails the test if fetch ever reads it."""

    def isatty(self) -> bool:
        return True

    def readline(self, size: int | None = -1, /) -> str:
        raise AssertionError("fetch prompted, but it should not have")


@pytest.fixture
def release(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> FakeRelease:
    return install_fake_release(tmp_path, monkeypatch)


def fetch(stdin: io.StringIO, **kwargs: object) -> tuple[dict[Robot, Path], str]:
    out = io.StringIO()
    paths = meshes.fetch(stdin=stdin, stdout=out, **kwargs)  # type: ignore[arg-type]
    return paths, out.getvalue()


def staging_dirs() -> list[Path]:
    root = meshes.data_dir()
    return (
        [p for p in root.iterdir() if p.name.startswith(".")] if root.exists() else []
    )


# --- the visual tables ----------------------------------------------------------------


def _urdf_quat(rpy: list[float]) -> np.ndarray:
    """URDF rpy (fixed axes X, then Y, then Z) as a w x y z quaternion."""
    r, p, y = (a / 2 for a in rpy)
    return np.array(
        [
            math.cos(r) * math.cos(p) * math.cos(y)
            + math.sin(r) * math.sin(p) * math.sin(y),
            math.sin(r) * math.cos(p) * math.cos(y)
            - math.cos(r) * math.sin(p) * math.sin(y),
            math.cos(r) * math.sin(p) * math.cos(y)
            + math.sin(r) * math.cos(p) * math.sin(y),
            math.cos(r) * math.cos(p) * math.sin(y)
            - math.sin(r) * math.sin(p) * math.cos(y),
        ]
    )


@pytest.mark.parametrize(("robot", "count"), [("nao", 39), ("pepper", 47)])
def test_visual_table_matches_the_urdf_visuals(robot: Robot, count: int):
    urdf, package = URDFS[robot]
    expected = []
    for link in ET.parse(urdf).getroot().findall("link"):
        for visual in link.findall("visual"):
            origin = visual.find("origin")
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            xyz = (
                origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
            ).split()
            rpy = (
                origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
            ).split()
            expected.append(
                (
                    link.get("name"),
                    mesh.get("filename", "").removeprefix(
                        f"package://{package}/meshes/"
                    ),
                    [float(v) for v in xyz],
                    _urdf_quat([float(v) for v in rpy]),
                    [float(v) for v in mesh.get("scale", "1 1 1").split()],
                )
            )
    table = meshes.visual_table(robot)
    assert len(table) == len(expected) == count
    for entry, (body, mesh, pos, quat, scale) in zip(table, expected, strict=True):
        assert (entry.body, entry.mesh) == (body, mesh)
        np.testing.assert_allclose(entry.pos, pos, atol=1e-6)
        assert (
            abs(abs(float(np.dot(entry.quat, quat))) - 1) < 1e-6
        )  # q and -q are equal
        assert list(entry.scale) == scale


@pytest.mark.parametrize("robot", ["nao", "pepper"])
def test_every_visual_table_body_exists_in_the_robots_model(robot: Robot):
    spec = mujoco.MjSpec.from_file(str(ROBOTS[robot].model_file))
    missing = [v.body for v in meshes.visual_table(robot) if spec.body(v.body) is None]
    assert missing == []


# --- fetch: the license in two steps --------------------------------------------------


def test_fetch_installs_every_robot_after_two_yes(release: FakeRelease):
    paths, out = fetch(Terminal(TWO_YES))
    assert paths == {
        "nao": meshes.data_dir() / f"V40-{release.release}",
        "pepper": meshes.data_dir() / f"pepper-1.0-{release.release}",
    }
    for robot, path in paths.items():
        assert meshes.installed(robot) == path
        accepted = json.loads((path / "ACCEPTANCE.json").read_text())
        assert accepted["release"] == release.release
        assert accepted["mesh_set"] == meshes.MESH_SETS[robot]
        assert accepted["archive_sha256"] == meshes.ARCHIVE_SHA256[robot]
        assert accepted["license_sha256"] == meshes.LICENSE_SHA256
    assert staging_dirs() == []

    # Step 1 says what this is, without the license; then the license, framed; then step 2.
    step1, rest = out.split(meshes.PROMPT_CONTINUE)
    licence, step2 = rest.split(meshes.PROMPT_ACCEPT)
    assert "optional" in step1 and "non-commercial" in step1
    assert "NAO" in step1 and "Pepper" in step1
    assert f"naoqi-meshes pepper-1.0 {release.release}" in step1
    assert LICENSE_TEXT.decode().strip() not in step1
    assert "──── Aldebaran's license for the meshes (CC BY-NC-ND 4.0)" in licence
    assert LICENSE_TEXT.decode().strip() in licence
    assert "──── End of license ────" in licence
    assert "for Aldebaran's NAO and Pepper meshes?" in licence
    assert "Installed Aldebaran's NAO meshes" in step2
    assert "Installed Aldebaran's Pepper meshes" in step2


@pytest.mark.parametrize("answer", ["y\n", "Yes\n", "yes please\n", "\n", ""])
def test_anything_but_yes_at_step_1_cancels_before_any_download(
    release: FakeRelease, answer: str
):
    with pytest.raises(
        meshes.MeshesError, match="not accepted; nothing was downloaded"
    ):
        fetch(Terminal(answer))
    assert release.downloads == []
    assert meshes.installed("nao") is None


@pytest.mark.parametrize("answer", ["y\n", "Yes\n", "\n", ""])
def test_anything_but_yes_at_step_2_cancels_before_the_archives(
    release: FakeRelease, answer: str
):
    with pytest.raises(meshes.MeshesError, match="not accepted"):
        fetch(Terminal("yes\n" + answer))
    assert release.downloads == [meshes.license_url(release.release)]
    assert meshes.installed("nao") is None and meshes.installed("pepper") is None


def test_a_stdin_that_is_not_a_terminal_is_refused_before_step_1(
    release: FakeRelease,
):
    out = io.StringIO()
    with pytest.raises(meshes.MeshesError, match="interactive terminal"):
        meshes.fetch(stdin=io.StringIO(TWO_YES), stdout=out)
    assert release.downloads == []
    assert meshes.PROMPT_CONTINUE not in out.getvalue()


def test_a_wrong_license_text_stops_before_step_2(
    release: FakeRelease, monkeypatch: pytest.MonkeyPatch
):
    monkeypatch.setattr(meshes, "LICENSE_SHA256", "0" * 64)
    out = io.StringIO()
    with pytest.raises(meshes.MeshesError, match="license text"):
        meshes.fetch(stdin=Terminal("yes\n"), stdout=out)
    assert meshes.PROMPT_ACCEPT not in out.getvalue()


def test_the_license_is_wrapped_on_screen_not_changed():
    text = "    " + " ".join(["word"] * 60) + "\n\nshort line\n"
    wrapped = meshes.wrap_license(text, 40)
    lines = wrapped.splitlines()
    assert max(len(line) for line in lines) <= 40
    assert all(line.startswith("    word") for line in lines[:-2])  # the indent kept
    assert lines[-1] == "short line"
    assert " ".join(wrapped.split()) == " ".join(text.split())  # the same words


def test_a_wrong_archive_is_refused(
    release: FakeRelease, monkeypatch: pytest.MonkeyPatch
):
    monkeypatch.setitem(meshes.ARCHIVE_SHA256, "nao", "0" * 64)
    with pytest.raises(meshes.MeshesError, match="NAO mesh archive doesn't match"):
        fetch(Terminal(TWO_YES))
    assert meshes.installed("nao") is None
    # The other robot still installed: one robot's failure undoes no other.
    assert meshes.installed("pepper") is not None
    assert staging_dirs() == []


def test_a_local_archive_is_used_and_checked(release: FakeRelease):
    paths, _ = fetch(
        Terminal(TWO_YES), robots=["nao"], archive=release.archive_paths["nao"]
    )
    assert meshes.installed("nao") == paths["nao"]
    assert meshes.archive_url("nao", release.release) not in release.downloads


def test_a_local_archive_needs_one_robot(release: FakeRelease):
    with pytest.raises(meshes.MeshesError, match="--archive needs --robot"):
        fetch(Untypeable(), archive=release.archive_paths["nao"])


def test_no_pinned_release_refuses(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(meshes, "RELEASE", None)
    with pytest.raises(meshes.MeshesError, match="no naoqi-meshes release is pinned"):
        fetch(Untypeable())


# --- fetch: robots ----------------------------------------------------------------------


def test_one_robot_is_fetched_alone(release: FakeRelease):
    paths, out = fetch(Terminal(TWO_YES), robots=["pepper"])
    assert set(paths) == {"pepper"}
    assert meshes.installed("pepper") == paths["pepper"]
    assert meshes.installed("nao") is None
    assert meshes.archive_url("nao", release.release) not in release.downloads
    assert "for Aldebaran's Pepper meshes?" in out


def test_a_robot_without_a_published_archive_is_left_out(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    release = install_fake_release(tmp_path, monkeypatch, robots=("nao",))
    paths, out = fetch(Terminal(TWO_YES))
    assert set(paths) == {"nao"}
    assert "No Pepper meshes are published for this naoqi-viewer yet" in out
    step1 = out.split(meshes.PROMPT_CONTINUE)[0]
    assert "naoqi-meshes pepper-1.0" not in step1
    assert meshes.installed("pepper") is None
    assert all("pepper" not in url for url in release.downloads)


def test_step_1_lists_only_the_robots_to_fetch(release: FakeRelease):
    fetch(Terminal(TWO_YES), robots=["nao"])
    _, out = fetch(Terminal(TWO_YES))
    assert "NAO meshes are already installed" in out
    step1 = out.split(meshes.PROMPT_CONTINUE)[0].split("Aldebaran's robot meshes")[1]
    assert "naoqi-meshes V40" not in step1 and "naoqi-meshes pepper-1.0" in step1


def test_a_fetch_removes_the_robots_installs_of_other_releases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    install_fake_release(tmp_path / "old", monkeypatch, release="r1")
    old, _ = fetch(Terminal(TWO_YES))
    install_fake_release(tmp_path / "new", monkeypatch, release="r2")
    monkeypatch.setattr(meshes, "data_dir", lambda: old["nao"].parent)
    new, _ = fetch(Terminal(TWO_YES), robots=["nao"])
    assert new["nao"].name == "V40-r2" and not old["nao"].exists()
    assert old["pepper"].exists()  # another robot's: not this fetch's


# --- fetch: install lifecycle ---------------------------------------------------------


def test_a_second_fetch_is_a_no_op_without_a_prompt(release: FakeRelease):
    first, _ = fetch(Terminal(TWO_YES))
    downloads = len(release.downloads)
    second, out = fetch(Untypeable())
    assert second == first
    assert "already installed" in out
    assert len(release.downloads) == downloads


def test_force_installs_again(release: FakeRelease):
    first, _ = fetch(Terminal(TWO_YES))
    (first["nao"] / "stale").write_text("from the previous install")
    second, _ = fetch(Terminal(TWO_YES), force=True)
    assert second == first
    assert not (second["nao"] / "stale").exists()
    assert meshes.installed("nao") == second["nao"]


def test_remove_deletes_every_install(release: FakeRelease):
    fetch(Terminal(TWO_YES))
    assert meshes.remove() == [meshes.data_dir()]
    assert meshes.installed("nao") is None and meshes.installed("pepper") is None
    assert meshes.remove() == []


def test_remove_one_robot_keeps_the_other(release: FakeRelease):
    paths, _ = fetch(Terminal(TWO_YES))
    assert meshes.remove("pepper") == [paths["pepper"]]
    assert meshes.installed("pepper") is None
    assert meshes.installed("nao") == paths["nao"]


def test_installed_needs_every_file_and_the_acceptance(release: FakeRelease):
    paths, _ = fetch(Terminal(TWO_YES))
    (paths["nao"] / "meshes" / "Torso_0.obj").unlink()
    assert meshes.installed("nao") is None

    paths, _ = fetch(Terminal(TWO_YES), force=True)
    (paths["nao"] / "ACCEPTANCE.json").unlink()
    assert meshes.installed("nao") is None


def _pin(monkeypatch: pytest.MonkeyPatch, release: FakeRelease, archive: bytes) -> None:
    """Pin and serve `archive` as the NAO's."""
    import hashlib

    monkeypatch.setitem(
        meshes.ARCHIVE_SHA256, "nao", hashlib.sha256(archive).hexdigest()
    )
    release.archives["nao"] = archive
    monkeypatch.setattr(
        meshes,
        "_download",
        lambda url: LICENSE_TEXT if url.endswith("/LICENSE") else archive,
    )


def test_an_archive_entry_outside_its_folder_is_refused(
    release: FakeRelease, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    evil = tmp_path / "evil.zip"
    shutil.copy(release.archive_path, evil)
    with zipfile.ZipFile(evil, "a") as archive:
        archive.writestr("escape.txt", "outside naoqi-meshes-V40-r<N>/")
    _pin(monkeypatch, release, evil.read_bytes())
    with pytest.raises(meshes.MeshesError, match="unexpected archive entry"):
        fetch(Terminal(TWO_YES), robots=["nao"])
    assert meshes.installed("nao") is None
    assert staging_dirs() == []
    assert not (tmp_path / "data" / "escape.txt").exists()


def test_an_incomplete_archive_leaves_no_install(
    release: FakeRelease, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    build = tmp_path / "incomplete"
    folder = write_release_tree(build, release.release)
    manifest = json.loads((folder / "manifest.json").read_text())
    del manifest["meshes"]["V40/Torso.dae"]
    (folder / "manifest.json").write_text(json.dumps(manifest))
    archive = zip_encrypted(build, folder.name, tmp_path / "incomplete.zip")
    _pin(monkeypatch, release, archive)
    with pytest.raises(meshes.MeshesError, match="lacks meshes: V40/Torso.dae"):
        fetch(Terminal(TWO_YES), robots=["nao"])
    assert meshes.installed("nao") is None
    assert staging_dirs() == []


# --- loading --------------------------------------------------------------------------


def _posed_bodies(model: mujoco.MjModel, robot: Robot) -> np.ndarray:
    data = mujoco.MjData(model)
    pose = NaoPose(
        angles={name: 0.3 for name in ROBOTS[robot].joint_names},
        torso_pos=(0.0, 0.0, 0.33),
        torso_quat=(1.0, 0.0, 0.0, 0.0),
    )
    PoseWriter(model).apply(data, pose)
    return np.concatenate([data.xpos.copy(), data.xquat.copy()], axis=1)


@pytest.mark.parametrize("robot", ["nao", "pepper"])
def test_apply_visuals_swaps_the_placeholders_for_meshes(
    release: FakeRelease, robot: Robot
):
    paths, _ = fetch(Terminal(TWO_YES), robots=[robot])
    model_file = str(ROBOTS[robot].model_file)
    placeholder = mujoco.MjSpec.from_file(model_file)
    spec = mujoco.MjSpec.from_file(model_file)
    meshes.apply_visuals(spec, paths[robot], robot)
    model = spec.compile()

    visual = [
        g
        for g in range(model.ngeom)
        if model.geom_group[g] == 1 and model.geom_contype[g] == 0
    ]
    assert all(model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH for g in visual)
    bodies = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g])
        for g in visual
    }
    table = meshes.visual_table(robot)
    assert bodies == {v.body for v in table}
    assert (
        model.ngeom
        == placeholder.compile().ngeom - _placeholder_count(robot) + len(table) + 1
    )  # the head's 2nd part

    textured = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "aldebaran_Head_0")
    flat = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "aldebaran_Head_1")
    assert (
        model.mat_texid[model.geom_matid[textured], mujoco.mjtTextureRole.mjTEXROLE_RGB]
        >= 0
    )
    np.testing.assert_allclose(
        model.mat_rgba[model.geom_matid[flat]], [0.2, 0.2, 0.2, 1]
    )

    np.testing.assert_allclose(
        _posed_bodies(model, robot),
        _posed_bodies(placeholder.compile(), robot),
        atol=1e-12,
    )
    # Every textured part shares one texture per PNG, not a copy each (a Pepper's screen has its own).
    assert [
        model.texture(t).name
        for t in range(model.ntex)
        if model.texture(t).name.startswith(meshes.TEXTURE_PREFIX)
    ] == ["aldebaran_texture_skin"]


def _atlas(model: mujoco.MjModel) -> np.ndarray:
    return (
        model.tex_data[: model.tex_height[0] * model.tex_width[0] * 3]
        .reshape(model.tex_height[0], model.tex_width[0], 3)
        .copy()
    )


def _aldebaran_model(path: Path) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(NAO_XML))
    meshes.apply_visuals(spec, path, "nao")
    return spec.compile()


def test_the_shell_painter_paints_the_coloured_part_and_the_eyes_grey(
    release: FakeRelease,
):
    paths, _ = fetch(Terminal(TWO_YES), robots=["nao"])
    model = _aldebaran_model(paths["nao"])
    painter = meshes.ShellPainter.find(model)
    assert painter is not None

    assert painter.paint("red")
    atlas = _atlas(model)
    assert (atlas[:2, 2:] == meshes.SHELL_RGB["red"]).all()  # the coloured part
    assert (atlas[2:, 2:] == meshes.EYE_RGB).all()  # the eyes: grey, whatever the shell
    assert (atlas[:, :2] == SKIN).all()

    version = painter.version
    assert not painter.paint("red")  # the same colour again: nothing to upload
    assert painter.version == version
    # The swatch is remembered once found, though painting took its blue away.
    assert painter.paint("grey") and painter.version == version + 1
    assert (_atlas(model)[:2, 2:] == meshes.SHELL_RGB["grey"]).all()


def test_no_shell_painter_without_the_meshes():
    model = mujoco.MjSpec.from_file(str(NAO_XML)).compile()
    assert meshes.ShellPainter.find(model) is None


@pytest.mark.parametrize(
    ("color", "version", "shell"),
    [
        # The names naoqi-sim publishes: a V4, a V5, a V6.
        ("Orange021C", "4.0.0", "orange"),
        ("LightBlue", "4.0.0", "light-blue"),
        ("RedP185C", "5.0.0", "red"),  # also what a real red V5 reports
        ("Blue", "5.0.0", "blue"),
        ("Grey", "6.0.0", "grey"),
        # Other names: the first colour word, wherever it is, case and spaces ignored.
        (" light blue ", None, "light-blue"),
        ("Blue2995C", "4.0.0", "blue"),
        ("BlueP326C", "4.0.0", "blue"),
        ("Red186C", None, "red"),
        ("GreyCoolGray8C", None, "grey"),
        ("GrayP431C", None, "grey"),
        (" greyish", None, "grey"),
        ("DarkRed", "5.0.0", "red"),
        ("NaoBlueGrey", None, "blue"),
        (None, "4.0.0", "orange"),
        (None, "5.0.0", "blue"),
        (None, "6.0.0", "grey"),
        ("PurpleP999C", "6.0.0", "grey"),  # a colour of no known family: the version's
        (None, "3.3.0", "light-grey"),
        ("", None, "light-grey"),
        (None, None, "light-grey"),
    ],
)
def test_shell_color(color: str | None, version: str | None, shell: str):
    assert meshes.shell_color(color, version) == shell


def _placeholder_count(robot: Robot = "nao") -> int:
    spec = mujoco.MjSpec.from_file(str(ROBOTS[robot].model_file))
    return sum(g.classname.name == ROBOTS[robot].visual_class for g in spec.geoms)


# --- the asset guard ------------------------------------------------------------------

_ASSET_SUFFIXES = {
    ".dae",
    ".stl",
    ".obj",
    ".msh",
    ".mesh",
    ".run",
    ".zip",
    ".png",
    ".jpg",
    ".jpeg",
    ".tga",
}


# The props' public-domain portraits (specs/props.md), allowed one by one: nothing else.
_PORTRAITS_DIR = Path("src/naoqi_viewer/portraits")
_PORTRAITS = {
    _PORTRAITS_DIR / f"{name}.png"
    for name in ("armstrong", "chawla", "schmid", "malenchenko")
}


def _assets(paths: list[Path]) -> list[Path]:
    return [
        p for p in paths if p.suffix.lower() in _ASSET_SUFFIXES and p not in _PORTRAITS
    ]


def test_no_mesh_texture_installer_or_archive_is_tracked():
    tracked = subprocess.run(
        ["git", "ls-files"], cwd=REPO, capture_output=True, text=True, check=True
    ).stdout.split()
    assert _assets([Path(f) for f in tracked]) == []


def test_the_package_holds_no_mesh_texture_or_archive():
    package = REPO / "src" / "naoqi_viewer"
    assert _assets([p.relative_to(REPO) for p in package.rglob("*")]) == []


def test_every_allowed_portrait_is_credited():
    attribution = (REPO / _PORTRAITS_DIR / "ATTRIBUTION.md").read_text()
    for portrait in _PORTRAITS:
        assert (REPO / portrait).is_file()
        assert f"`{portrait.name}`" in attribution


# --- CI's pseudo-terminal driver ------------------------------------------------------

_CI_DRIVER = REPO / "scripts" / "ci_fetch_meshes.py"

# The driver runs fetch-meshes on a pseudo-terminal (the standard library's pty), which Windows
# lacks; CI runs it on Linux (specs/ci.md).
posix_terminal = pytest.mark.skipif(
    sys.platform == "win32", reason="the CI driver needs a POSIX pseudo-terminal"
)

# Stands in for fetch-meshes: insists on a terminal, asks its two questions as it does, and
# needs `yes` to each.
_FAKE_FETCH = f"""
import sys
if not sys.stdin.isatty():
    sys.exit("not a terminal")
for prompt in ({meshes.PROMPT_CONTINUE!r}, {meshes.PROMPT_ACCEPT!r}):
    sys.stdout.write("some explanation\\n" + prompt)
    sys.stdout.flush()
    if sys.stdin.readline().strip() != "yes":
        sys.exit(3)
print("installed")
"""


@posix_terminal
def test_the_ci_driver_types_yes_at_both_questions():
    result = subprocess.run(
        [sys.executable, str(_CI_DRIVER), "--", sys.executable, "-c", _FAKE_FETCH],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert meshes.PROMPT_ACCEPT.strip() in result.stdout
    assert "installed" in result.stdout


@posix_terminal
def test_the_ci_driver_fails_when_no_prompt_comes():
    result = subprocess.run(
        [
            sys.executable,
            str(_CI_DRIVER),
            "--",
            sys.executable,
            "-c",
            "print('no prompt')",
        ],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 1
    assert "no license question ever came" in result.stderr


# --- touch zones on the meshes -------------------------------------------------------


def _zone_world() -> mujoco.MjModel:
    """A body showing a 10 cm mesh cube (its top at z 0.05, its front at x 0.05) with three
    zones: one above the top and tilted, a box in front of the front, one off the body."""
    spec = mujoco.MjSpec()
    corners = [
        (x, y, z) for x in (-0.05, 0.05) for y in (-0.05, 0.05) for z in (-0.05, 0.05)
    ]
    spec.add_mesh(name="cube", uservert=[c for corner in corners for c in corner])
    body = spec.worldbody.add_body(
        name="hand", pos=[0.3, 0.2, 0.5], quat=[0.92388, 0, 0, 0.38268]
    )
    body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="cube", group=1)
    tilted = np.array([0.3, 0.0, 1.0]) / np.linalg.norm([0.3, 0.0, 1.0])
    zones = [
        ("touch_Top", mujoco.mjtGeom.mjGEOM_ELLIPSOID, [0.0, 0.01, 0.065], tilted),
        ("touch_Front", mujoco.mjtGeom.mjGEOM_BOX, [0.03, 0.0, 0.0], None),
        (
            "touch_Away",
            mujoco.mjtGeom.mjGEOM_ELLIPSOID,
            [0.0, 0.2, 0.2],
            np.array([0, 0, 1.0]),
        ),
    ]
    for name, kind, pos, zaxis in zones:
        geom = body.add_geom(
            name=name, type=kind, pos=pos, size=[0.01, 0.01, 0.003], group=4
        )
        if zaxis is not None:
            quat = np.zeros(4)
            mujoco.mju_quatZ2Vec(quat, zaxis)
            geom.quat = quat
    return spec.compile()


def test_touch_zones_move_onto_the_surface_under_them():
    model = _zone_world()
    away = model.geom("touch_Away")
    away_before = (away.pos.copy(), away.quat.copy())
    meshes.fit_touch_zones(model)

    top = model.geom("touch_Top")
    np.testing.assert_allclose(
        top.pos, [-0.0045, 0.01, 0.05], atol=1e-4
    )  # along its own normal
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, top.quat)
    np.testing.assert_allclose(
        rotation.reshape(3, 3)[:, 2], [0, 0, 1], atol=1e-6
    )  # flat on it
    front = model.geom("touch_Front")
    np.testing.assert_allclose(front.pos, [0.05, 0.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(
        front.quat, [1, 0, 0, 0], atol=1e-9
    )  # a box keeps its turn
    # No surface of its body under it: unchanged.
    np.testing.assert_array_equal(away.pos, away_before[0])
    np.testing.assert_array_equal(away.quat, away_before[1])
