cmake_minimum_required(VERSION 3.5)

# [CHANGE] Updated project name to reflect the folder rename
project(ur_impedance_control)

# Use C++14 standard
set(CMAKE_CXX_STANDARD 14)
add_definitions("-Wall -Wextra")

# ==========================================
# 0. OUTPUT CONFIGURATION (IMPORTANT)
# ==========================================
# Automatically place all compiled executables into the 'run' folder
# located at: ~/artc_robotics_ws/run
# Logic: Go up two levels from src/ur_impedance_control to workspace root
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/../../run)

# ==========================================
# 1. FIND DEPENDENCIES
# ==========================================
find_package(Eigen3 REQUIRED)
find_package(ur_rtde REQUIRED)
find_package(Threads REQUIRED)

# ==========================================
# 2. INCLUDE DIRECTORIES
# ==========================================
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  /usr/include/eigen3
)

# Define library variable for cleaner linking
set(RTDE_LIBS ur_rtde::rtde Threads::Threads)

# ==========================================
# 3. EXECUTABLE TARGETS
# ==========================================

# --- A. PRODUCTION CONTROLLERS ---

# [MILESTONE V2] The Stable, Overdamped Controller
# Features: No oscillation, Z-axis fix, Soft feel, Command Deadband.
add_executable(controller_v2_overdamped src/controller_v2_overdamped.cpp)
target_link_libraries(controller_v2_overdamped ${RTDE_LIBS})

# [DEV / LAB] The Optimization Sandbox
# Use this target to test new features before merging.
add_executable(optimized_controller src/optimized_controller.cpp)
target_link_libraries(optimized_controller ${RTDE_LIBS})

# [LEGACY] The Original Simple Controller
# Basic mass-spring-damper implementation.
add_executable(simple_controller src/simple_controller.cpp)
target_link_libraries(simple_controller ${RTDE_LIBS})

# [MILESTONE V33] The Silky Smooth Controller (Admittance)
# Features: High Damping (B=350), Smart Integral, Zero Overshoot.
add_executable(controller_v3 src/controller_v3.cpp)
target_link_libraries(controller_v3 ${RTDE_LIBS})


# --- B. UNIT TESTS & TOOLS ---

# 1. Math Offline (Logic check, no robot)
add_executable(test_math_offline src/tests/test_math_offline.cpp)
target_link_libraries(test_math_offline Threads::Threads)

# 2. Sensor Drift Recorder (Measure ghost forces)
add_executable(test_sensor_drift src/tests/test_sensor_drift.cpp)
target_link_libraries(test_sensor_drift ${RTDE_LIBS})

# 3. Robot Telemetry (Connection test)
add_executable(test_robot_telemetry src/tests/test_robot_telemetry.cpp)
target_link_libraries(test_robot_telemetry ${RTDE_LIBS})

# 4. Drag and Return (Virtual spring test)
add_executable(test_drag_and_return src/tests/test_drag_and_return.cpp)
target_link_libraries(test_drag_and_return ${RTDE_LIBS})

# 5. Complex Simulation (Model simulation)
add_executable(test_complex_simulation src/tests/test_complex_simulation.cpp)
target_link_libraries(test_complex_simulation ${RTDE_LIBS})

# 6. Parameter Tuning Tool
add_executable(test_parameter_tuning src/tests/test_parameter_tuning.cpp)
target_link_libraries(test_parameter_tuning ${RTDE_LIBS})

# 7. Benchmark (Standard ServoL Comparison)
add_executable(servo_l_benchmark src/servo_l_benchmark.cpp)
target_link_libraries(servo_l_benchmark ${RTDE_LIBS})
