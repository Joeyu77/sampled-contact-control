# ur3_admittance_control

ROS 2 (Humble) package for admittance control on a UR3 robot using C++.

Designed for incremental validation, including offline math checks, robot telemetry, parameter tuning, and basic interaction tests.

---

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- colcon / CMake
- UR3 robot on the same network
- RTDE enabled on the robot

---

## Workspace layout

This package is part of a standard ROS 2 workspace.  
Only the source directory should be committed.

artc_robotics_ws/
├── build/
├── install/
├── log/
└── src/
    └── ur3_admittance_control/
        ├── CMakeLists.txt
        ├── include/
        │   ├── FramesMath.hpp
        │   ├── RobotState.hpp
        │   ├── TaskJointMapping.hpp
        │   ├── UR3Kinematics.hpp
        │   └── UR3Transport.hpp
        └── src/
            ├── simple_controller.cpp
            └── tests/
                ├── test_math_offline.cpp
                ├── test_robot_telemetry.cpp
                ├── test_parameter_tuning.cpp
                ├── test_drag_and_return.cpp
                └── test_complex_simulation.cpp

---

## Build

cd ~/artc_robotics_ws  
colcon build --symlink-install  
source install/setup.bash

---

## Run

List executables:

ros2 pkg executables ur3_admittance_control

Run the controller:

ros2 run ur3_admittance_control simple_controller

---

## Tests

Offline math test:

colcon test --packages-select ur3_admittance_control --ctest-args -R test_math_offline  
colcon test-result --verbose

Robot telemetry test (read-only):

colcon test --packages-select ur3_admittance_control --ctest-args -R test_robot_telemetry  
colcon test-result --verbose

---

## Safety

- Start with read-only tests
- Keep speeds and workspace limits low
- Verify axis directions before motion
- Keep the emergency stop within reach

---

## Git ignore

build/  
install/  
log/  
**/build/
