# Python: no upper bound

**Status:** Done

Implements the settled behavior in `specs/project.md` ("Python version"): `requires-python` becomes `>=3.12`, with no upper bound. It leaves out a Python-version matrix in CI (the spec's open question 2).

## Scope

- `pyproject.toml` — `requires-python = ">=3.12"`
- `uv.lock` — re-locked for the wider range (the dependencies' cp314/cp315 wheels)
- `specs/project.md`, `specs/_overview.md`, `README.md` — the range, and why it is open-ended

## Steps

1. Drop `<3.14` from `requires-python`; `uv lock`.
2. Check the lock holds cp314 wheels of every runtime dependency for the three platforms.
3. Run the fast tier on Python 3.14 in a separate environment (`UV_PROJECT_ENVIRONMENT=… uv sync --dev --python 3.14`, then `uv run --python 3.14 pytest`).

## Verification

Lint, type check and the fast tier on 3.12 (the dev venv); the fast tier on 3.14.6: 405 passed (Dec 8, 2026).
