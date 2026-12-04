# Meshes per robot, and the license in two steps

**Status:** Done

Implements `specs/meshes.md` (one release with an archive per robot, `installed(robot)`, `--robot`, the two license steps, other releases' installs removed, no painter for a Pepper, the visual tables), `specs/cli.md` (`fetch-meshes --robot`) and `specs/ci.md` (the pseudo-terminal driver answering both questions). It also changes naoqi-meshes' `build.py` and README to build a release with both robots' archives. Publishing `r2` and pinning it are the maintainer's: the Pepper's installer asks its user to accept Aldebaran's license, which only the maintainer does. Until then the pin stays on `r1`, with no Pepper archive.

## Scope

- `src/naoqi_viewer/meshes.py` — `RELEASE`, `MESH_SETS`, `ARCHIVE_SHA256`, `published`, per-robot install directories and `installed(robot)`, `remove(robot)`, `fetch(robots=...)` with the two steps and the wrapped license, `apply_visuals(..., robot)`, the visual table per robot
- `src/naoqi_viewer/models/nao_visuals.json` — renamed from `aldebaran_visuals.json`
- `src/naoqi_viewer/models/pepper_visuals.json` — the Pepper's 47 entries, from its URDF
- `src/naoqi_viewer/model.py` — `resolve_variant` and `load_world` per robot, no painter for a Pepper
- `src/naoqi_viewer/viewer_process.py` — the painter for a NAO only, the attribution per robot
- `src/naoqi_viewer/cli.py` — `--robot`
- `scripts/ci_fetch_meshes.py` — answers each `Type yes to` question
- `tests/mesh_archive.py`, `tests/test_meshes.py` (the CI driver's tests included), `tests/test_cli.py`, `tests/test_model.py`, `tests-e2e/support.py`, `tests-e2e/test_meshes_live.py` — the tests below
- `../naoqi-meshes/build.py`, `../naoqi-meshes/README.md` — `--robot nao|pepper`, the Pepper's pinned installer (SHA-256 `51c7bd7bcb4f4f4c0d4d4718d57574ceca43fc87c89f44a5649b55c1b21677da`) and its 47 meshes, one `SHA256SUMS` for a release built in two runs

## Steps

1. Pins: `RELEASE = "r1"`, `MESH_SETS = {"nao": "V40", "pepper": "pepper-1.0"}`, `ARCHIVE_SHA256 = {"nao": <r1's hash>, "pepper": None}`; archive names, URLs and install directories from the robot's mesh set.
2. Visual tables: rename the NAO's, generate the Pepper's from its URDF; `visual_table(robot)`.
3. `installed(robot)`, `remove(robot=None)`, the removal of other releases' directories after a fetch.
4. `fetch`: which robots (missing, published), step 1's screen, the license downloaded, checked, wrapped between its rules, step 2's question, then each robot downloaded, checked, unlocked, recorded, moved into place.
5. `apply_visuals(spec, directory, robot)`, `load_world` and `resolve_variant` per robot, the painter for a NAO only.
6. CLI `--robot`, the CI driver, the fast tests on test-built archives of both robots, the e2e test per robot.
7. naoqi-meshes: `build.py --robot`, with the Pepper's installer pinned (`ros-naoqi/pepper_meshes_installer` at `bd833d96b78f874cbf958d8634b8f38284b7da0d`, MD5 `9e78f24b52838e704210881f92c0983d` and its SHA-256), its 47 visual meshes and torso check, the license from `ros-naoqi/pepper_meshes` (same hash); `SHA256SUMS` covering every archive in `build/out`; the README's release steps for `r2`.
8. Maintainer (after merge): `uv run build.py --release r2 --robot nao --prefix build/prefix`, then `uv run build.py --release r2 --robot pepper` (Aldebaran's Pepper installer, its license accepted in the terminal), `gh release create r2 build/out/*`, then pin `r2` and both hashes in `meshes.py` and run the e2e meshes test.

## Verification

- `tests/test_meshes.py`: the two steps (each `yes` needed; `y`, empty, EOF cancel at each; non-terminal refused before step 1; nothing downloaded before the second `yes`, the license not before the first); step 1 lists only robots to fetch; the license wrapped between its rules; `--robot` fetches one robot and leaves the other; a robot with no archive is left out; `--archive` needs `--robot`; an older release's directory is removed; `apply_visuals` on both robots; the Pepper table against its URDF; the asset guard.
- `tests/test_cli.py`: `fetch-meshes --robot`, `--remove --robot`, the usage errors.
- The CI driver answers both questions against a fake command under `pty`.
- naoqi-meshes: `uv run build.py --help` and a dry check of the Pepper's table against the URDF (the installer is the maintainer's to run).
- `uv run ruff check .`, `uv run ruff format --check .`, `uv run pyright`, `uv run pytest`. The plan is `Done` once this passes; `r2`'s publication and pin are tracked as the maintainer's follow-up in the PR, not as this plan's.
