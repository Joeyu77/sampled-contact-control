# UR hardware experiments

This directory contains the original RTDE laboratory programs and their robot-specific headers. The [telemetry notebook](diagnostics/monitor_ur3_6d_offset.ipynb) connects to a UR3. The [UR16e trajectory program](src/compliant_trajectory_tracking.cpp) sends motion commands. The offline [C++ example](../../examples/compliance_response.cpp) builds independently.

To build the hardware programs, install Eigen and the UR RTDE C++ development package, then use the project root:

```sh
cmake -S . -B build/robot -G Ninja -DSCC_BUILD_ROBOT=ON
cmake --build build/robot
```

Some programs embed the original laboratory IP address, joint configuration, tool frame or force thresholds. The [historical experiments](../../docs/ur-hardware-experiments.md) describe that setup. The automated numerical suite exercises the offline controllers and simulator.
