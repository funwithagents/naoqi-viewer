# Placeholder look

**Status:** Done

Implements [model.md](../specs/model.md) ("Placeholder visuals"). Reshapes the placeholder so it reads as a NAO: a wider head with ringed grey eyes and grey ear speakers, a chest narrowing to the waist, white hand covers, fuller thigh and shin shells, rounded feet. Still primitives of our own, sized from the URDF frames and NAO's general look, never from the meshes. Kinematics, collision geoms, sites and cameras are unchanged.

## Scope

- `src/naoqi_viewer/models/nao.xml`: the `nao_visual` geoms of the torso, head, arms, hands, legs and feet; `nao_dark` replaces `nao_accent`; `nao_eye` becomes the grey LED face; the touch parts and zones moved onto the new surfaces (chest button, hand pads, foot bumpers turned into the rounded toe).
- `specs/model.md`: Placeholder visuals, Touch zones.

## Steps

1. Torso: a wide chest ellipsoid over a narrower belly, a battery bulge at the back, a grey waist band, white hips.
2. Head: a slightly wider shell; eyes as a dark ring and a grey LED face placed on the shell's surface; grey ear speakers with a dark centre. The shell's front stays behind both head cameras.
3. Arms: a fuller upper arm and forearm, a white hand cover over a grey palm.
4. Legs and feet: ellipsoid thigh and shin shells over the grey joints; a rounded shoe on a thin grey sole whose underside stays at the sole frame.
5. Touch parts and zones on the new surfaces, at the URDF's sensor frames (see [the touch zones plan](202612031430_touch-zones.md), step 1).
6. Look at front, side, back, three-quarter and top renders, with and without the zones, and adjust.

## Verification

- The existing model tests: visual-only geoms, head cameras seeing none of the head, each zone overlapping its own part only and no other, no zone seen by a head camera.
- `uv run ruff check .`, `uv run ruff format .`, `uv run pyright`, `uv run pytest`.
