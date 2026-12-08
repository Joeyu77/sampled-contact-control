# Sampled Contact Control

**How do virtual mass, damping, stiffness and sampling period determine contact stability?** This project compares force-output impedance and motion-output admittance control under delayed force feedback, using MATLAB and an independent MuJoCo simulation.

**Fixed endpoint compliance under servo uncertainty.** At 5 mm/N actual endpoint compliance, a 1 N force step reaches 90% by 688 ms with fresh or one-period-old feedback. The design retains local stability at both 8 and 24 kN/m for ±10% servo natural-frequency and ±20% damping-ratio errors. Run `uv run --locked python scripts/reproduce.py --suite endpoint` on this research branch. [Controller, certificates and MuJoCo validation](docs/endpoint-admittance.md)

The controller study holds the physical plant at 3 kg and evaluates 1,458 parameter combinations. One admittance controller damps disturbances with either constant sensor age. Repeating five stale samples followed by three fresh ones gives a growing mode of 6.79% per cycle. A further 48 cases measure the response-time cost of stabilizing hard contact through virtual damping and servo tuning. The study publishes the switching sequence, growth bounds, held-out conditions and reproduction command. [Controller parameters and results / 控制律与参数研究](https://github.com/Joeyu77/sampled-contact-control/blob/eb225eee0d2dcd717f8a8201a04c2211203ab15e/docs/controller-parameters.md) · [Draft research PR](https://github.com/Joeyu77/sampled-contact-control/pull/2)

To reproduce this experiment, check out `feat/contact-control` and run `uv run --locked python scripts/reproduce.py --suite parameters` with base MATLAB R2025b on PATH. The UR model comparison below applies the controls to a separate robot-dependent experiment.

[Research code](https://github.com/Joeyu77/sampled-contact-control/tree/feat/contact-control) · [Reproduction guide](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/docs/reproduction.md) · [Model comparison and data](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/docs/age-damping.md)

![Bounds on growth per sample as virtual mass and contact stiffness change](https://raw.githubusercontent.com/Joeyu77/sampled-contact-control/eb225eee0d2dcd717f8a8201a04c2211203ab15e/simulation/results/parameter-bounds.png)

*Each segment bounds growth per sample. An upper endpoint below 1 guarantees local decay for all allowed sample sequences in the model. A lower endpoint above 1 identifies a repeating sequence with growth.*

## What changes when you switch arms?

![Contact stability across UR5e, UR10e and UR16e models and the effect of measurement age on UR16e response time](docs/media/arm-comparison.png)

*Left: under the same joint angles and a 40 kN/m normal contact, values below 1 indicate locally decaying perturbations. Right: time to reach 90% of free-space displacement after a force step. Each sample is either current or one 8 ms period old.*

| UR model | Apparent mass along the contact normal | Worst growth factor, fixed damping 40 | Worst growth factor, age-scheduled damping |
| --- | ---: | ---: | ---: |
| UR5e | 1.672 kg | 0.8840 | 0.8890 |
| UR10e | 2.336 kg | 1.0157 | 0.9770 |
| UR16e | 2.371 kg | 1.0228 | 0.9806 |

The same UR16e-tuned gains suppressed growth in the UR10e and UR16e simulations. The UR5e already showed decay with the original controller. On the UR16e, current force readings gave a 384 ms impedance response with scheduled damping versus 744 ms with robust fixed damping. Consistently stale readings reversed the trade-off: 840 ms versus 744 ms. These are local, unloaded-model results at the specified pose. [Experiment protocol](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/docs/age-damping.md)

## Run the baseline from main

The default checkout builds the hardware-independent C++ controllers and reproduces the UR16e sampled-contact benchmark. Install uv, CMake ≥ 3.20, Ninja and a C++14 compiler, then run:

```sh
git clone https://github.com/Joeyu77/sampled-contact-control.git
cd sampled-contact-control
uv run --locked python scripts/reproduce.py --suite offline
```

Add base MATLAB R2025b to PATH and use `--suite all` to regenerate the analytical reference tables before running MuJoCo. Each run creates a new output directory and checks numerical results against the committed data. [Baseline reproduction](docs/reproduction.md) · [Baseline findings](docs/contact-stability.md)

| Directory | What belongs there |
| --- | --- |
| [include/sampled_contact](include/sampled_contact) | Public C++ controller API |
| [examples](examples) and [tests](tests) | Minimal force-pulse example and analytical tests |
| [matlab](matlab) and [simulation](simulation) | Analytical model, independent MuJoCo dynamics and reference data |
| [scripts](scripts) | Reproduction entry point |
| [hardware/ur_rtde](hardware/ur_rtde) | Opt-in UR hardware adapter, laboratory programs and diagnostics |

## Reproduce the three-arm comparison

The review branch adds sample-age damping and two more robot models to the baseline. In a fresh directory:

```sh
git clone --branch feat/contact-control https://github.com/Joeyu77/sampled-contact-control.git
cd sampled-contact-control
uv run --locked python scripts/reproduce.py --suite offline
```

With MATLAB R2025b on PATH, replace `--suite offline` with `--suite all` to regenerate the analytical reference tables before the independent simulator checks. Each run writes to its own directory under `build/reproductions/`.

To reproduce the exact tables on this page, run `git switch --detach 955c717923d9026b87660f294685dffe44c99c6d` in the research checkout before running the suite. [Draft research PR](https://github.com/Joeyu77/sampled-contact-control/pull/2) · [Contribution guide](CONTRIBUTING.md)

| To explore | Start here |
| --- | --- |
| Use the force-output impedance law or the motion-output admittance law | [C++ controller](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/include/sampled_contact/axis_compliance.hpp) |
| Compare sample-age damping against a fixed-gain baseline | [MATLAB experiment](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/matlab/studyAgeDamping.m) |
| Inspect the independent six-joint simulations and numerical checks | [MuJoCo validation](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/simulation/verify_age_damping.py) |
| Explore the original RTDE hardware experiments | [UR hardware notes](docs/ur-hardware-experiments.md) |

## 中文导览

本项目研究机械臂的阻抗控制、导纳控制，以及测力时序对接触稳定性的影响。比较不同机型时固定关节角、接触法向与控制周期，并从各自 URDF 计算末端等效质量。上表汇总的是 4,096 种长度为 12 的周期排列中最坏的局部增长因子。代码、参考数据和复现脚本位于研究分支。 [测力时序研究](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/docs/contact-stability.md) · [跨机械臂实验](https://github.com/Joeyu77/sampled-contact-control/blob/feat/contact-control/docs/age-damping.md)
