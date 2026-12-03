# Robot identity and shell colour

**Status:** Done

Implements [source.md](../specs/source.md) ("The robot"), [viewer.md](../specs/viewer.md) ("Status overlay", "Shell colour"), [meshes.md](../specs/meshes.md) ("Loading", "Shell colour"), [api.md](../specs/api.md) (`ViewerStatus`, the renderers) and [testing.md](../specs/testing.md) (the mock's robot keys). The viewer reads which robot it shows from the `RobotConfig/` keys a NAO publishes, names it in the overlay and in `status()`, and paints the Aldebaran meshes' coloured parts in its colour. The placeholder visuals stay uncoloured, and there is no colour in the config.

## Scope

- `src/naoqi_viewer/source.py`: `TargetInfo.robot_type`, `robot_version`, `robot_color` and `robot`; `identify` reads the four keys in one `getListData`.
- `src/naoqi_viewer/meshes.py`: one texture per PNG in `apply_visuals`; `ShellColor`, `SHELL_RGB`, `shell_color`, `ShellPainter`.
- `src/naoqi_viewer/viewer.py`: the `robot` overlay line; `ViewerState(shell=...)` repainting on a new colour; `run` uploading the painted textures; `run(..., shell=)`, `run_headless(..., shell=)`.
- `src/naoqi_viewer/viewer_process.py`: the painter built and painted `light-grey` for `aldebaran`, handed to both loops and to `OffscreenRenderer`, which rebuilds its renderers on a new `version`; `robot` and `robot_color` in `status`.
- `src/naoqi_viewer/client.py`: `ViewerStatus.robot`, `robot_color`, read with `.get`.
- `tests/mock_naoqi.py`: the `robot` argument.
- `tests/test_source.py`, `tests/test_meshes.py`, `tests/test_viewer.py`, `tests/test_viewer_process.py`, `tests/test_client.py`, `tests/fake_viewer_process.py`, `tests-e2e/test_meshes_live.py`: the tests below.

## Steps

1. `TargetInfo`: the three fields (default `None`) and the `robot` property; `identify` reads `RobotConfig/Body/Type`, `Body/Version`, `Body/Color`, `Head/Color` through `ALMemory.getListData`, strips, maps empty to `None`, takes the body colour else the head's, and leaves all three `None` when the call fails. The connection log line names the robot.
2. Mock: `MockNaoqi(robot={...})` writes the keys into its memory at start, on every target.
3. `apply_visuals`: textures keyed by PNG file, `aldebaran_texture_<stem>`, each added once.
4. `shell_color` and `SHELL_RGB` as the spec's table: the first colour word in the name (letters only, `lightblue` before `blue`), else the version, else `light-grey`, with `light-blue` for a V4's pale blue; `ShellPainter.find(model) -> ShellPainter | None`, which locates the `aldebaran_texture_*` textures and the `8 38 224` pixels, upper half for the coloured part, lower half for the eyes (checking MuJoCo's row order for `tex_data`), `paint` (the eyes always `EYE_RGB` grey), `version`, `texture_ids`.
5. `ViewerState(shell=)`: in `update()`, the colour from `source.info`, painted when it changes, the changed texture ids kept for `run` to upload (`take_repainted()`); `run` calls `handle.update_texture` for them outside the lock. The overlay's `robot` line.
6. Viewer process: build and paint the painter before the loop, pass it to the loop and to `OffscreenRenderer` (rebuild on a new version); status fields; client and fake viewer process.
7. Specs back to `Implemented`, overview status rows, this plan `Done`.

## Verification

- Fast tier: `identify` on each target with and without robot keys, with body or head colour only, and `robot` labels (`5.0.0`, `3.3.0`, `6.0.0`, odd values); `shell_color` over naoqi-sim's five names (`Orange021C`, `LightBlue`, `RedP185C`, `Blue`, `Grey`), other names (a colour word anywhere, the first of two, none), versions and neither; `ShellPainter` on a test atlas (upper swatch painted, eyes' swatch grey, repaint a no-op, placeholder model without one); `apply_visuals` sharing one texture; `ViewerState` overlay line and repaint when `info` changes; `status` carrying `robot`/`robot_color` through the real protocol and as `None` from a viewer that omits them; the real headless viewer with meshes is not run (tests use the placeholder).
- E2e: `test_meshes_live.py` paints `red` on the real atlas and sees it in a render; checked here with the installed `r1` meshes, and against the red NAO V5 (`robot NAO V5 · RedP185C` in a windowed mirror).
- `uv run ruff check .`, `uv run ruff format .`, `uv run pyright`, `uv run pytest`.
