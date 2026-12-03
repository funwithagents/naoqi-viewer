---
code:
  - src/naoqi_viewer/meshes.py
  - src/naoqi_viewer/model.py
  - src/naoqi_viewer/models/aldebaran_visuals.json
  - src/naoqi_viewer/cli.py
  - .github/workflows/ci.yml
  - scripts/ci_fetch_meshes.py
tests:
  - tests/test_meshes.py
  - tests-e2e/test_meshes_live.py
---

# Meshes

**Status:** Implemented

## Purpose

This spec covers how each user gets Aldebaran's NAO meshes in a way the license allows, and how the viewer loads them in place of the placeholder visuals ([model.md](model.md)). The meshes are CC BY-NC-ND 4.0, not Apache-2.0. Aldebaran allows redistribution only where the user explicitly types or clicks "yes". So nothing from the meshes may enter this repository, a package or an image. Without them, naoqi-viewer works fully with its placeholder visuals.

The meshes come from [funwithagents/naoqi-meshes](https://github.com/funwithagents/naoqi-meshes). That repository runs Aldebaran's installer once, converts the meshes to OBJ with PNG textures, and publishes them as an encrypted release archive. naoqi-viewer downloads that archive and unlocks it only after the user types `yes`. naoqi-viewer needs no Collada converter, no Docker and no Linux binary, so `fetch-meshes` works the same on macOS and Linux.

## Decided

### What naoqi-viewer relies on from naoqi-meshes

A release `r<N>` of `funwithagents/naoqi-meshes` provides, for the `V40` mesh set (the meshes the V5 URDF uses; the tag numbers releases of this repository, not robot versions):

- `naoqi-meshes-V40-r<N>.zip`, encrypted with ZipCrypto under a fixed password, which `meshes.py` holds as a constant. Python's `zipfile` reads it, with no added dependency.
- `LICENSE`, the CC BY-NC-ND 4.0 text, identical to `ros-naoqi/nao_meshes`'s (SHA-256 `993af1e3328c63ad28770c756d6133fcf2f76d5e48c4a0bf6720057b3d872310`).
- Inside the archive, under `naoqi-meshes-V40-r<N>/`:
  - `manifest.json` (`format: 1`) maps each URDF visual mesh path (`V40/HeadPitch.dae`) to its parts. Each part is `{"obj", "texture" | null, "rgba" | null}`, with exactly one of `texture` and `rgba` set.
  - The OBJs are in their source DAE's frame and units, unscaled, so the URDF's visual origin and `scale` place them.
  - `meshes/*.obj`, `textures/*.png`, `NOTICE` and `LICENSE`.

Releases are immutable. naoqi-viewer pins one tag and its archive's SHA-256 (`meshes.RELEASE`, `meshes.ARCHIVE_SHA256`), with the mesh set in `meshes.MESH_SET`. A new release reaches users only through a naoqi-viewer change that bumps the pin.

### Location

- Everything lives in `platformdirs.user_data_dir("naoqi-viewer")/meshes/V40-r<N>/`: the archive's contents (`manifest.json`, `meshes/`, `textures/`, `NOTICE`, `LICENSE`) and `ACCEPTANCE.json`. The JSON files are read and written as UTF-8 on every platform.
- Nothing is ever written to the working tree. `.gitignore` and the asset guard (see Testing) back this up.
- `meshes.installed() -> Path | None` returns that directory when `ACCEPTANCE.json` is there, `manifest.json` covers every mesh of the visual table, and every file the manifest names exists. Otherwise it returns `None`. [model.md](model.md)'s `resolve_variant` relies on it.

### `naoqi-viewer fetch-meshes [--archive PATH] [--force]`

1. **Already installed**: if `installed()` finds a complete install of the pinned release, the command says so, prints the path and exits 0 without prompting. `--force` removes that install and runs every step again.
2. **Notice**: the command says what it downloads and from where, that the meshes are Aldebaran's work under CC BY-NC-ND 4.0, that they are **non-commercial**, and that naoqi-viewer's Apache-2.0 license does not cover them.
3. **License text**: the release's `LICENSE`, downloaded and checked against its SHA-256, then printed in full. On a mismatch the command stops.
4. **Acceptance**: the user must type `yes` in full. No default, no `y`, no flag, no environment variable. Anything else aborts before the archive is downloaded, including EOF or a stdin that is not a terminal. Automation, CI included, goes through a pseudo-terminal that types the answer, like a person would (see Testing).
5. **Download**: the pinned release's archive, checked against `ARCHIVE_SHA256` and refused on mismatch. `--archive PATH` uses a local copy with the same check.
6. **Unlock**: extract with the password into a staging directory under `meshes/`. Only entries under `naoqi-meshes-V40-r<N>/` are written, and no path may leave that directory. Check that the manifest's `format` is 1 and that it covers the visual table.
7. **Record**: write `ACCEPTANCE.json` with the UTC timestamp, the license SHA-256, the archive SHA-256, the release and the naoqi-viewer version.
8. **Atomic result**: only a complete staging directory is moved into place (`os.replace`). An interrupted or failed run leaves no partial install for `installed()` to accept, and no staging directory.

Downloads use `urllib.request` with a timeout. A failed download names the URL.

### `naoqi-viewer fetch-meshes --remove`

`--remove` deletes `meshes/` from the data directory (every release), after printing the path. It asks for no confirmation, since the meshes can be fetched again. It exits 0 when nothing is installed.

### Aldebaran visual table (`models/aldebaran_visuals.json`)

- A committed table, one entry per URDF link that has a visual mesh (39 of them): the body name in `nao.xml`, the mesh path (`V40/HeadPitch.dae`, the manifest key), position, orientation (`w x y z`) and scale.
- It is taken once from the vendored URDF's `<visual>` elements (`<mesh filename="package://nao_meshes/meshes/...">` with its origin and scale), which are BSD-3 like the rest of the URDF. It holds names and placements only, never mesh data.
- Like `nao.xml`, it is maintained by hand. `tests/test_meshes.py` checks it against the URDF and checks that every body it names exists in `nao.xml`.

### Loading (`variant="aldebaran"`)

[model.md](model.md)'s `load_world` calls `meshes.apply_visuals(spec, installed_dir)` on the `nao.xml` spec before compiling. It:

- removes every placeholder geom (class `nao_visual`);
- for each table entry and each of its manifest parts, adds a mesh asset (the OBJ's absolute path, the table's scale) and one visual-only mesh geom (`contype=conaffinity=0`, group 1, class `nao_visual`) on the matching body, at the table's placement;
- gives each geom a material: one with the part's PNG as its texture, or the part's `rgba`. **A PNG is one texture**, however many parts use it (`aldebaran_texture_<file stem>`): every textured part of `r1` shares Aldebaran's atlas, which would otherwise be loaded 39 times (640×400, 0.75 MB each), and the shell colour (below) paints one texture rather than 39.

After compiling, `load_world` calls `meshes.fit_touch_zones(model)`. The touch zones ([model.md](model.md), Touch zones) are placed on the placeholder's shapes, which the meshes do not follow: a hand zone would sit inside the larger mesh hand, a head zone above the mesh head. So each zone (`touch_*`, group 4) is moved onto the surface of its own body's visuals: a ray from 5 cm outside the zone, along its normal, finds the surface, and the zone's centre moves there; 25 rays across it give the surface's tilt, and an ellipsoid or cylinder zone is turned to it (a box zone, the foot bumpers, keeps its turn; a tilt over 45° is ignored). A zone with no surface of its body under it stays where it is. This happens in the compiled model in memory, like the meshes themselves: nothing measured from the meshes is written anywhere.

Kinematics, joints, sensors, cameras and collision geoms are untouched, so both variants behave the same. The ghost ([viewer.md](viewer.md)) draws the group 1 geoms, so it shows the meshes too, recolored translucent.

### Shell colour

A NAO's shell is white, with coloured parts in one colour that tells robots apart: orange or light blue (a teal) for a V4, metallic blue or red for a V5, metallic dark grey for a V6. The Aldebaran meshes show those parts (the top and back of the head, the chest, the shoulders, the ankles and the feet) through one swatch of the atlas, the "Colored part", painted blue in `r1`. The viewer paints that swatch in the colour of the robot it shows. The placeholder visuals are not coloured: the window's status overlay names the robot ([viewer.md](viewer.md)).

**Which colour** (`shell_color(color, version) -> ShellColor`), from the target's `robot_color` and `robot_version` ([source.md](source.md)):

1. The colour the robot names, by the first colour word in its name, letters only, case ignored: `lightblue` → `light-blue`, `red` → `red`, `orange` → `orange`, `blue` → `blue`, `grey` or `gray` → `grey`. The names a NAO is expected to report, and that naoqi-sim publishes, are `Orange021C` and `LightBlue` for a V4, `RedP185C` and `Blue` for a V5, `Grey` for a V6. Only `RedP185C` has been read on a real robot (a red NAO V5), so any other name is read the same way: `BlueP326C` → `blue`, `GreyCoolGray8C` → `grey`, `DarkRed` → `red`, `NaoBlueGrey` → `blue` (the first word wins). The overlay shows the name as read ([viewer.md](viewer.md)), so a robot painted by a guess still says what it reported.
2. Else (no name, or one with no colour word), by the robot's major version: `4` → `orange`, `5` → `blue`, `6` → `grey`, each the version's usual colour.
3. Else (no robot read yet, a desktop `naoqi-bin`, another version): `light-grey`, a neutral colour no NAO was sold in, so an unidentified robot never passes for one version.

| `ShellColor` | RGB | Matches |
| --- | --- | --- |
| `orange` | `254 80 0` | Pantone 021 C, the `Orange021C` of an orange V4 |
| `light-blue` | `0 145 170` | A light blue V4's teal, Pantone 326 C (owners report the name `BlueP326C`), deeper and a little bluer than Pantone's own sRGB value (`0 178 169`), which reads green and pale on screen |
| `red` | `165 22 42` | A V5's metallic red, matched by eye: deeper than the Pantone 185 C its `RedP185C` names, which is a flat print colour |
| `blue` | `38 64 128` | A V5's metallic blue, matched by eye |
| `grey` | `94 98 104` | A V6's metallic dark grey, matched by eye; a shade lighter than the atlas's own structure grey so the parts stay readable |
| `light-grey` | `185 188 192` | No robot: neutral, lighter than the V6 grey and darker than the white shell |

There is no colour in the viewer's config: the colour is the robot's. A simulator chooses it by publishing the robot's keys, as naoqi-sim does.

**How it is painted** (`ShellPainter.find(model) -> ShellPainter | None`, in the viewer process):

- Built on the compiled `aldebaran` model, before anything renders. It finds the atlas texture(s) and, in each, the swatch: the pixels of `r1`'s coloured-part blue, `8 38 224`, in the atlas's upper half as the PNG is drawn and the eyes' swatch: the same blue, in its lower half. It keeps both swatches' positions, since they lose that colour once painted. A model with no such swatch (the placeholder, or a future release without it) gets no painter.
- `paint(colour) -> bool` writes the colour's RGB into the coloured part's pixels of `model.tex_data`, and `EYE_RGB`, a neutral grey `150 152 156`, into the eyes' (whatever the robot, so no eyes look lit in `r1`'s blue; showing the robot's real eye LEDs is a later feature), returns whether anything changed, and counts the changes in `version`. The viewer process paints `light-grey` before the window opens, then the robot's colour whenever it changes ([viewer.md](viewer.md)).
- A painted texture reaches the screen by being uploaded again to every OpenGL context that holds it: `handle.update_texture` for the window, and the offscreen renderers of camera frames are rebuilt ([api.md](api.md)). Paints are rare (a connection, a reconnection to another robot), so either costs nothing that matters.
- The change exists only in the viewer process's memory, like the rest of the compiled model (What never happens, below): nothing is written next to the install.

### Sim mode and camera frames

No special case. With the meshes installed, `"auto"` resolves to `"aldebaran"` in sim mode as in mirror mode, so `camera_frame` renders can show mesh pixels (for example the hands and feet seen by `CameraBottom`). A caller who wants frames without them sets `variant: "placeholder"` ([config.md](config.md)). The window, when there is one, shows the attribution ([viewer.md](viewer.md)).

### What never happens

There is no command to export the meshes or a model that includes them, and no caching to a shared location, CI included. The compiled model with Aldebaran meshes exists only in memory.

### Testing

- **Fast tier (`tests/test_meshes.py`)**: no Aldebaran file and no network. The tests build an archive of their own at test time: small hand-written OBJs, a PNG and a manifest, zipped and encrypted with ZipCrypto by a small writer in `tests/mesh_archive.py` (Python's `zipfile` only reads encrypted entries, and Windows has no `zip` command), shaped as `zip -r -e` shapes it: deflated files, unencrypted folder entries. Info-ZIP's `unzip -t` accepts its archives and refuses a wrong password. The archive is served through a monkeypatched download function, with the pins monkeypatched to its hashes. These tests cover:
  - `fit_touch_zones` on a body of its own (a mesh cube, turned): a tilted zone above the top moves down its normal onto it and lies flat on it, a box zone in front moves onto the front and keeps its turn, a zone with no surface under it is left alone;
  - the acceptance prompt: only `yes` proceeds, while `y`, an empty line, EOF and a non-terminal stdin abort before any archive download;
  - wrong license and archive hashes;
  - unlocking, and a path-escaping entry refused;
  - `installed()`, complete or not;
  - a second fetch being a no-op, `--force`, `--remove`, and the atomic result;
  - `apply_visuals`: no placeholder geom left, a mesh geom per table body, the same body poses as the placeholder, one texture per PNG;
  - `shell_color` over naoqi-sim's five names, other names (case and spaces, a colour word anywhere, the first of two, none), versions and neither, and `ShellPainter` on a test atlas with both blue swatches: the upper one painted, the eyes' one grey, `paint` with the same colour a no-op, the placeholder model without a painter;
  - the visual table against the URDF;
  - the **asset guard**: `git ls-files` lists no `.dae`, `.stl`, `.obj`, `.msh`, `.run` or `.zip`, nor a texture image outside the docs, and `src/naoqi_viewer/` holds none. The one exception is the props' four public-domain portraits, named one by one in `src/naoqi_viewer/portraits/` next to their `ATTRIBUTION.md` ([props.md](props.md)): any other image there, or one missing from the attribution, fails the guard.
- **E2e tier (`tests-e2e/test_meshes_live.py`)**: runs against a real install. It **skips** when `installed()` is `None`, unless `NAOQI_VIEWER_REQUIRE_MESHES` is set, which turns the skip into a failure. It needs no NAOqi: it loads `load_world(variant="aldebaran")`, poses it with `PoseWriter`, renders offscreen, and checks that every table body carries a mesh geom and that the render differs from the placeholder one. It also finds the painter's swatch in the real atlas (`r1`'s layout is what the painter relies on), and checks that painting it `red` turns pixels of the render red. And it checks that every touch zone sits on its body's mesh: a ray along its normal from outside meets that body's mesh within 1 mm of the zone's centre.
- **CI (`meshes` job, [ci.md](ci.md))**: `scripts/ci_fetch_meshes.py` runs `naoqi-viewer fetch-meshes` under a pseudo-terminal (the standard library's `pty`) and types `yes`. Then `pytest tests-e2e/test_meshes_live.py` runs with `NAOQI_VIEWER_REQUIRE_MESHES=1`. The archive is fetched on every run and never cached. `pty` is POSIX only: the driver's two fast-tier tests skip on Windows, and the `meshes` job runs on Linux. What is platform-specific in the meshes (the data directory, extraction, paths handed to MuJoCo) is covered on all three platforms by the fast tier's test-built archive.

## Open questions

1. **The colour names**: only `RedP185C` has been read on a real robot. A real robot that reports another name confirms or extends the list; the colour-word rule covers it meanwhile. A V4 or V5 that reports no colour (an older system) shows its version's usual colour. Only orange is a Pantone colour as printed (light blue starts from one); the other RGB values are matched by eye to photographs, and a better reference can replace them.

The pinned release is `r1`: all 39 meshes, each one textured part sharing Aldebaran's texture atlas.
