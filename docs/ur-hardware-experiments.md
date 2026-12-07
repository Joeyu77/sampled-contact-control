# ur_impedance_control

This is the historical laboratory write-up. Directory names and ROS commands below refer to the original workspace. For the current source layout and CMake build, see the [hardware guide](../hardware/ur_rtde/README.md).

## 中文说明

`ur_impedance_control` 是一个基于 ROS 2 Humble、C++ 和 RTDE 的 UR 机器人阻抗控制工程。

本项目面向真实机器人接触任务。工程围绕三条主线展开：

```text id="21v7p5"
1. 纯阻抗控制
2. 移动轨迹中的阻抗控制
3. 盲插入 / Peg-in-Hole 项目
```

项目使用力反馈、笛卡尔空间阻抗模型、坐标系映射、重力补偿和安全限幅，实现机器人在接触环境中的柔顺运动、轨迹交互和插入任务。

---

## 核心功能

* 笛卡尔空间阻抗控制
* Position-Based Impedance Control, PBIC
* 虚拟质量-弹簧-阻尼模型
* F/T 传感器清零与 bias compensation
* force deadzone 和 low-pass filtering
* Tool frame / Base frame 坐标映射
* 重力与负载补偿
* 轨迹执行中的柔顺控制
* 螺旋搜索
* 盲插入状态机
* RTDE 实时通信与机器人控制

---

## 核心算法

阻抗控制的核心模型为：

```text id="6jpji4"
M x_ddot + B x_dot + K x = F_ext
```

其中：

```text id="l4efcz"
M      虚拟质量
B      虚拟阻尼
K      虚拟刚度
F_ext  外部作用力
x      末端相对目标位姿的偏移
```

机器人通过该模型在外力作用下产生柔顺响应。
外力移除后，机器人会通过虚拟弹簧-阻尼系统回到目标位姿。

---

## 项目结构

```text id="2rguiw"
artc_robotics_ws/
└── src/
    └── ur_impedance_control/
        ├── CMakeLists.txt
        └── src/
            ├── tests/
            ├── spiral steps/
            ├── simple_controller.cpp
            ├── impedance_controller.cpp
            ├── impedance_auto_test.cpp
            ├── controller_v2_overdamped.cpp
            ├── controller_v3.cpp
            ├── servo_l_benchmark.cpp
            ├── pure_elastic_trajectory_tracking.cpp
            ├── compliant_trajectory_tracking.cpp
            ├── experiment0_zeroing.cpp
            ├── experiment1_benchmark.cpp
            ├── experiment2.cpp
            ├── spiral_search_test.cpp
            ├── peg_insertion_test.cpp
            ├── ur16e_spiral_insertion.cpp
            └── plot_experiment0_v2.py
```

---

## 主要模块

### 1. 纯阻抗控制

该模块用于验证机器人在外力作用下的柔顺响应和自动回中能力。

主要文件：

```text id="fap107"
simple_controller.cpp
impedance_controller.cpp
impedance_auto_test.cpp
controller_v2_overdamped.cpp
controller_v3.cpp
servo_l_benchmark.cpp
```

主要内容：

* 末端柔顺控制
* 外力推动响应
* 松手后自动回中
* 阻尼和刚度调试
* 超调和振荡抑制
* servoL / servoJ 控制测试

---

### 2. 移动轨迹中的阻抗控制

该模块用于验证机器人在执行轨迹时的柔顺交互能力。

主要文件：

```text id="32wdcc"
pure_elastic_trajectory_tracking.cpp
compliant_trajectory_tracking.cpp
```

主要内容：

* 轨迹跟踪
* 外力作用下的轨迹暂停
* 外力作用下的柔顺让步
* 外力消失后的轨迹恢复
* 真实时间和虚拟时间记录
* 接触过程中的数据记录

---

### 3. 盲插入 / Peg-in-Hole 项目

该模块用于验证阻抗控制在装配任务中的应用。

主要文件：

```text id="x4wh10"
spiral_search_test.cpp
peg_insertion_test.cpp
experiment2.cpp
ur16e_spiral_insertion.cpp
```

主要内容：

* 接触检测
* 姿态对准
* XY 平面螺旋搜索
* 插入状态机
* 插入成功 / 失败判断
* 失败后的安全退出

插入任务状态机：

```text id="v98622"
APPROACH
ALIGN
SEARCH
INSERT
DONE / FAILED
```

---

## 测试程序

测试程序位于：

```text id="zragm4"
src/ur_impedance_control/src/tests/
```

主要测试文件：

```text id="4rzqu2"
test_1_telemetry.cpp
test_2_sensor_zero.cpp
test_3_admittance_logic.cpp
test_4_coordinate_mapping.cpp
test_5_gravity_compensation.cpp
test_6_gravity_closure.cpp
test_7_force_reset.cpp
test_parameter_tuning.cpp
test_drag_and_return.cpp
test_complex_simulation.cpp
test_search_trajectory.cpp.save
```

推荐测试顺序：

```text id="jrka0e"
1. Telemetry 只读检查
2. F/T 传感器清零
3. 阻抗方向逻辑检查
4. 坐标系映射检查
5. 重力补偿检查
6. Force reset 检查
7. 阻抗参数调试
8. 拖动回位测试
9. 移动轨迹阻抗控制测试
10. 螺旋搜索与盲插入测试
```

---

## 环境要求

* Ubuntu 22.04
* ROS 2 Humble
* colcon / CMake
* C++17
* Eigen
* UR RTDE C++ library
* UR robot with RTDE enabled
* Robot and control computer on the same network

---

## 构建方法

```bash id="89dz2q"
cd ~/artc_robotics_ws
colcon build --symlink-install
source install/setup.bash
```

只构建本 package：

```bash id="6qnrrh"
colcon build --symlink-install --packages-select ur_impedance_control
source install/setup.bash
```

---

## 运行方法

查看可执行文件：

```bash id="pua5kc"
ros2 pkg executables ur_impedance_control
```

运行主控制器：

```bash id="gfm4n0"
ros2 run ur_impedance_control simple_controller
```

运行具体实验时，以 `ros2 pkg executables ur_impedance_control` 输出的可执行文件名称为准。

---

## 安全说明

本项目包含真实机器人运动控制程序。运行任何运动测试前，请确认：

* 机器人处于可控状态
* RTDE 连接正常
* F/T 传感器已清零
* 坐标方向已经验证
* 急停按钮可触达
* 工作空间内没有人员和障碍物
* 速度、加速度和工作空间限制处于安全范围内

如出现振荡、方向错误、突然加速或异常力反馈，应立即停止程序。

---

# ur_impedance_control

## Overview

`ur_impedance_control` is a ROS 2 Humble C++ project for impedance-based compliant control on UR robots using RTDE.

The project focuses on three main directions:

```text id="wf1dbo"
1. Pure impedance control
2. Impedance control during trajectory execution
3. Blind insertion / Peg-in-Hole tasks
```

It combines force feedback, Cartesian impedance modeling, frame transformation, gravity compensation, safety constraints, and RTDE-based robot control for contact-rich robotic tasks.

---

## Features

* Cartesian impedance control
* Position-Based Impedance Control, PBIC
* Virtual mass-spring-damper dynamics
* F/T sensor zeroing and bias compensation
* Force deadzone and low-pass filtering
* Tool-frame / base-frame coordinate mapping
* Gravity and payload compensation
* Compliance during trajectory execution
* Spiral search
* Peg-in-hole state machine
* RTDE-based real-robot control

---

## Core Model

The impedance model is:

```text id="veres7"
M x_ddot + B x_dot + K x = F_ext
```

where:

```text id="b1523h"
M      virtual mass
B      virtual damping
K      virtual stiffness
F_ext  external force
x      end-effector displacement from the target pose
```

The robot responds compliantly to external force and returns to the target pose through the virtual spring-damper behavior.

---

## Project Structure

```text id="0m1mia"
artc_robotics_ws/
└── src/
    └── ur_impedance_control/
        ├── CMakeLists.txt
        └── src/
            ├── tests/
            ├── spiral steps/
            ├── simple_controller.cpp
            ├── impedance_controller.cpp
            ├── impedance_auto_test.cpp
            ├── controller_v2_overdamped.cpp
            ├── controller_v3.cpp
            ├── servo_l_benchmark.cpp
            ├── pure_elastic_trajectory_tracking.cpp
            ├── compliant_trajectory_tracking.cpp
            ├── experiment0_zeroing.cpp
            ├── experiment1_benchmark.cpp
            ├── experiment2.cpp
            ├── spiral_search_test.cpp
            ├── peg_insertion_test.cpp
            ├── ur16e_spiral_insertion.cpp
            └── plot_experiment0_v2.py
```

---

## Main Modules

### 1. Pure Impedance Control

Key files:

```text id="3g53x9"
simple_controller.cpp
impedance_controller.cpp
impedance_auto_test.cpp
controller_v2_overdamped.cpp
controller_v3.cpp
servo_l_benchmark.cpp
```

Focus:

* compliant end-effector control
* external force response
* spring return after release
* damping and stiffness tuning
* overshoot and oscillation reduction
* servoL / servoJ stability

---

### 2. Impedance Control During Trajectory Execution

Key files:

```text id="h9h0pv"
pure_elastic_trajectory_tracking.cpp
compliant_trajectory_tracking.cpp
```

Focus:

* trajectory tracking
* contact-triggered pause
* compliant yielding
* trajectory recovery after force release
* real time and virtual time logging
* contact data recording

---

### 3. Blind Insertion / Peg-in-Hole

Key files:

```text id="3qr22f"
spiral_search_test.cpp
peg_insertion_test.cpp
experiment2.cpp
ur16e_spiral_insertion.cpp
```

Focus:

* contact detection
* alignment
* XY spiral search
* insertion state machine
* success / failure detection
* safe exit after failure

Insertion states:

```text id="c8tfub"
APPROACH
ALIGN
SEARCH
INSERT
DONE / FAILED
```

---

## Tests

Test files are located in:

```text id="wqbjo0"
src/ur_impedance_control/src/tests/
```

Main tests:

```text id="mn2zog"
test_1_telemetry.cpp
test_2_sensor_zero.cpp
test_3_admittance_logic.cpp
test_4_coordinate_mapping.cpp
test_5_gravity_compensation.cpp
test_6_gravity_closure.cpp
test_7_force_reset.cpp
test_parameter_tuning.cpp
test_drag_and_return.cpp
test_complex_simulation.cpp
test_search_trajectory.cpp.save
```

Recommended order:

```text id="qah0k2"
1. Read-only telemetry
2. F/T sensor zeroing
3. Impedance direction logic
4. Coordinate mapping
5. Gravity compensation
6. Force reset
7. Impedance parameter tuning
8. Drag-and-return
9. Trajectory impedance control
10. Spiral search and blind insertion
```

---

## Requirements

* Ubuntu 22.04
* ROS 2 Humble
* colcon / CMake
* C++17
* Eigen
* UR RTDE C++ library
* UR robot with RTDE enabled
* Robot and control computer on the same network

---

## Build

```bash id="fgiceq"
cd ~/artc_robotics_ws
colcon build --symlink-install
source install/setup.bash
```

Build this package only:

```bash id="6tiujl"
colcon build --symlink-install --packages-select ur_impedance_control
source install/setup.bash
```

---

## Run

List executables:

```bash id="de9sv3"
ros2 pkg executables ur_impedance_control
```

Run the main controller:

```bash id="7xmgc9"
ros2 run ur_impedance_control simple_controller
```

For other experiments, use the executable names returned by:

```bash id="u7nl75"
ros2 pkg executables ur_impedance_control
```

---

## Safety

This project contains real-robot motion control programs. Before running any motion test, make sure that:

* the robot is in a safe and controllable state
* RTDE connection is stable
* F/T sensor is zeroed
* coordinate directions are verified
* emergency stop is reachable
* the workspace is clear
* velocity, acceleration, and workspace limits are safe

Stop the program immediately if oscillation, wrong direction, sudden acceleration, or abnormal force feedback occurs.
