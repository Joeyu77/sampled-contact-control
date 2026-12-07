# Reproduce the UR16e baseline

From the repository root run `uv run --locked python scripts/reproduce.py --suite offline`. This configures CMake, builds the C++ example and tests, reproduces the 32 MuJoCo period maps and 2,304 trajectory samples, checks CSVs and renders the figure. It uses published MATLAB reference tables. Requirements are uv, CMake ≥ 3.20, Ninja and a C++14 compiler.

With base MATLAB R2025b available on PATH, `uv run --locked python scripts/reproduce.py --suite all` first regenerates the analytical sweep and damping-design results. The generated tables feed the independent six-joint simulator in the same run. Use `--suite matlab` for the analytical stage alone. Each invocation writes to a fresh directory under `build/reproductions/`; `--output PATH` selects another parent.

The project pins Python 3.12.13 and the package hashes in `uv.lock`. CSV comparisons use a relative tolerance of 2×10⁻⁶ and absolute tolerance of 10⁻⁸. MuJoCo checks the same side of the stability boundary as MATLAB and a growth-factor difference below 5×10⁻⁵. Tied maximizing binary patterns can differ between eigensolvers. The input robot description is stored locally with its [upstream license](../matlab/model/LICENSE.upstream).

For a C++-only build:

```sh
cmake -S . -B build/cpp -G Ninja
cmake --build build/cpp
ctest --test-dir build/cpp --output-on-failure
```

Use `<sampled_contact/axis_compliance.hpp>` or link `sampled_contact::compliance` from another CMake project using `add_subdirectory`. The default build runs offline. See the [hardware guide](../hardware/ur_rtde/README.md) for the optional RTDE targets.
