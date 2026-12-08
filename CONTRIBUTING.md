# Contributing

Thanks for your interest in naoqi-viewer. This page says how the project is run, so you know what to expect before you spend time on it.

## Feedback: yes, please

Issues are the way in, at [github.com/funwithagents/naoqi-viewer/issues](https://github.com/funwithagents/naoqi-viewer/issues):

- **Bug reports.** Say what you ran (the command or the config), what it was pointed at (a real robot, naoqi-sim or a desktop `naoqi-bin`, the robot and its NAOqi version), your OS, what you expected, what happened, and the terminal's output. A small script that reproduces it is the best possible report.
- **Differences from the robot.** naoqi-viewer's job is to show the robot as it is. If the window shows a pose, a camera picture or a person differently from your robot, that is exactly what the project wants to know: what the robot did, what the window showed, a screenshot, the robot and its NAOqi version.
- **Questions.** If the README left you guessing, that is a documentation bug worth an issue too.

## Pull requests

Pull requests are welcome. For anything more than a small fix, open an issue first, so we agree on the approach before you write the code.

The project is spec-driven (see below): a change to behaviour updates its spec under [specs/](specs/_index.md) in the same pull request, and keeps the statuses and the spec frontmatter honest, as [AGENTS.md](AGENTS.md) describes. Before pushing, run lint, format, the type check and the fast tier (the commands are below). CI runs the live tier against a naoqi-sim NAOqi for every pull request, forks included, so you don't need a robot or naoqi-sim on your machine. Contributions are under the project's license, Apache-2.0.

## How it is developed

- **Specs first.** Each concept has one spec under [specs/](specs/_index.md), the design with its reasons, its measurements and its open questions; [specs/_overview.md](specs/_overview.md) is the architecture. Each spec names the code and tests it governs, and a test keeps that map and the statuses honest.
- **Plans.** A settled spec becomes an implementation plan under [plans/](plans/_index.md), then code.
- **Two test tiers.** `tests/` is fast and deterministic, with no network: a real headless viewer against an in-process mock NAOqi. `tests-e2e/` runs against a real NAOqi given by `NAOQI_URL`.
- **CI on every change**: lint, format and types, the fast tier on Linux, macOS and Windows, the meshes install, and the live tier against naoqi-sim's NAOqi 2.1, headless and with a window ([specs/ci.md](specs/ci.md)).
- **[AGENTS.md](AGENTS.md) is the operating manual** for anyone, or any coding agent, working in the repository: the project map, the verification gate, how specs and plans are kept in step with the code.

## Working in a checkout

```bash
uv sync --dev
uv run naoqi-viewer view                     # watches a NAOqi on 127.0.0.1:9559

uv run ruff check .
uv run ruff format .
uv run pyright
uv run pytest                                          # the fast tier: in-process mock NAOqi, no network
NAOQI_URL=tcp://127.0.0.1:9559 uv run pytest tests-e2e # the live tier, against a running NAOqi
```

`NAOQI_VIEWER_E2E_WINDOW=1` adds the live tests that need a window.

**Never commit Aldebaran's meshes or textures**, or anything derived from them (CC BY-NC-ND 4.0): they live only in the user data directory that `naoqi-viewer fetch-meshes` installs them in. The robot models in the repository are converted from the open URDFs in `third_party/` and drawn with shapes of our own.
