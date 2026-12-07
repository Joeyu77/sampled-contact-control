# Contributing

Use a short branch name that describes the change, such as `feat/contact-control` or `fix/force-frame`. Write Conventional Commit subjects such as `feat(control): schedule damping by sample age`, `test(simulation): verify tool-frame signs` or `docs(readme): explain reproduction steps`.

Start baseline changes from `main`. The default branch contains the C++ library, tests, UR16e simulation benchmark and optional hardware programs. The cross-arm damping study is under review in [PR #2](https://github.com/Joeyu77/sampled-contact-control/pull/2). Base follow-up work for that study on `feat/contact-control`.

## Reviewing a controller or robot model

1. Describe the inputs, output, units, frame and sampling interval. Keep reusable dynamics separate from the device connection.
2. For a new robot, record the upstream model revision, license, tool frame, pose, payload and assumed servo bandwidth. Specify whether you match joint angles or Cartesian pose across robots.
3. Compare with a fixed-gain baseline on the same inputs. Report the conditions that improved, regressed or became unstable.
4. Run `uv run --locked python scripts/reproduce.py --suite offline` from the research checkout. Changes to the analytical model can be checked with `--suite all` and MATLAB R2025b. Include the command, versions, resulting numerical differences and any unverified hardware assumptions in the pull request.
