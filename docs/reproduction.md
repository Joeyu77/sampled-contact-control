# Reproduce the contact-control experiments

Run these commands from the research checkout. The offline suite requires Git, uv, CMake ≥ 3.20, Ninja and a C++14 compiler on PATH. The full suite also requires base MATLAB R2025b with the `matlab` executable on PATH. Numerical references were generated on Windows with MATLAB R2025b Update 5 and GCC 14.2. The project pins Python 3.12.13 and resolves MuJoCo 4.1.0, NumPy and Matplotlib from the checked-in uv lockfile.

```sh
uv run --locked python scripts/reproduce.py --suite offline
uv run --locked python scripts/reproduce.py --suite all
```

## Controller parameters on a common plant

With uv and MATLAB R2025b on PATH, run `uv run --locked python scripts/reproduce.py --suite parameters` to regenerate the 1,458-row MATLAB grid and 48 servo/damping cases, replay the 19 MuJoCo cases and render the mass-ratio figure. This suite runs independently of the robot models and C++ build. See [controller parameters and results](controller-parameters.md) for equations, gain-selection constraints and uncertainty bounds.

For fixed actual endpoint compliance under servo identification error, run `uv run --locked python scripts/reproduce.py --suite endpoint`. This separate MATLAB and MuJoCo study reproduces the controller search, continuous uncertainty bounds and force-step trials. [Endpoint study and assumptions](endpoint-admittance.md)

## Full and offline suites

Each invocation creates and prints a new directory in `build/reproductions/`. Use `--output PATH` to choose another parent. The offline suite builds the C++ library example and tests, writes its pulse trace, runs MuJoCo against published MATLAB predictions, and regenerates the figures. The full suite first regenerates the MATLAB tables and uses those new tables for the MuJoCo comparison. To run only the MATLAB stage, select `--suite matlab`.

The runner compares CSV headers, row counts, categorical fields and numerical results to the committed baselines (relative tolerance 2×10⁻⁶, absolute 10⁻⁸). Equally maximizing periodic sequences can differ with eigensolver rounding. Their radii are compared, and the selected sequences for the cross-engine checks are replayed. The independent MATLAB/MuJoCo comparison permits an absolute growth-factor difference of 5×10⁻⁵ and checks the side of the stability boundary. Free-space response times must agree to one 8 ms control period. The plots are regenerated from these tables.

| Location | Responsibility |
| --- | --- |
| [include/sampled_contact](../include/sampled_contact) | Header-only control laws. Positive force and displacement share one task-space axis. No dependency on a robot model or simulator. |
| [examples](../examples), [tests](../tests) | A force-pulse example and analytical tests. CMake consumers can link `sampled_contact::compliance`. |
| [hardware/ur_rtde](../hardware/ur_rtde) | Original UR RTDE hardware programs. They are opt-in with `-DSCC_BUILD_ROBOT=ON` and require Eigen and ur_rtde. |
| [matlab](../matlab) | Robot apparent mass, sampled contact dynamics, parameter selection and enumerated stability tests. |
| [simulation](../simulation) | Independent six-joint MuJoCo dynamics, free-space trials and plots. |
| [scripts/reproduce.py](../scripts/reproduce.py) | Build and experiment orchestration, output isolation and baseline comparison. |

For a C++-only build, run `cmake -S . -B build/cpp -G Ninja`, `cmake --build build/cpp`, then `ctest --test-dir build/cpp --output-on-failure`. Include `<sampled_contact/axis_compliance.hpp>` to use the library. Construct `SampleAgeCompliance(mass, fresh_B, stale_B, stiffness)`, choose `forSampleAge(age_samples)` from the force acquisition timestamp, and pass the previous motion state into the selected controller. Zero denotes the current sample and one the immediately preceding sample; other ages raise an exception.

## Robot models and scope

All three included URDFs come from Universal Robots commit `024dc7653059ccc73c6bccab82c0890270040ac0`. The committed files suffice for all experiments. To regenerate them from that checkout use `matlab/model/export_urdf.py CHECKOUT --models ur5e ur10e ur16e` with Python, xacro and PyYAML. Inertias and the world-to-tool0 chain are retained; contact is modeled explicitly as a unilateral spring. The model license accompanies the files. [Upstream revision](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/024dc7653059ccc73c6bccab82c0890270040ac0)

Robot comparisons use the same joint angles and world-Z normal. Each arm supplies its own mass matrix and Jacobian, and the impedance law uses that arm's calculated apparent mass. Gains transfer without retuning. This represents three unloaded UR e-Series models, with free tangential response and an assumed position servo. Applying the protocol to a different kinematic family requires its joint layout, tool frame and independently identified servo dynamics.
