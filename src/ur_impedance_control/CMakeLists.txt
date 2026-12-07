cmake_minimum_required(VERSION 3.5)

# Project Name: Universal Robots Impedance/Admittance Control Suite
project(ur_impedance_control)

# C++ Standard: C++14 is required for ur_rtde compatibility
set(CMAKE_CXX_STANDARD 14)

option(SCC_BUILD_ROBOT "Build UR RTDE robot programs" ON)
add_library(sampled_contact_compliance INTERFACE)
target_include_directories(sampled_contact_compliance INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
add_executable(compliance_response src/compliance_response.cpp)
target_link_libraries(compliance_response PRIVATE sampled_contact_compliance)
include(CTest)
if(BUILD_TESTING)
  add_executable(test_compliance src/tests/test_compliance.cpp)
  target_link_libraries(test_compliance PRIVATE sampled_contact_compliance)
  add_test(NAME compliance_dynamics COMMAND test_compliance)
endif()
if(NOT SCC_BUILD_ROBOT)
  return()
endif()

# Compiler Flags: Enable warnings to catch potential errors
add_definitions("-Wall -Wextra")

# ==========================================
# 1. FIND DEPENDENCIES
# ==========================================
find_package(Eigen3 REQUIRED)
find_package(ur_rtde REQUIRED)
find_package(Threads REQUIRED)

# ==========================================
# 2. INCLUDE DIRECTORIES (CRITICAL)
# ==========================================
# This ensures CMake looks in your 'include' folder for 'ur16e_kinematics.hpp'
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  /usr/include/eigen3
)

# Shared library variable for cleaner linking
# Links against ur_rtde and system threading libraries
set(RTDE_LIBS ur_rtde::rtde Threads::Threads)

# ==========================================
# 3. EXECUTABLE TARGETS
# ==========================================

# --- A. MAIN CONTROLLERS ---

# [TARGET] Optimized Controller (The Final Version)
# [LEGACY] V33 Silky Smooth Controller
add_executable(controller_v3 src/controller_v3.cpp)
target_link_libraries(controller_v3 ${RTDE_LIBS})

# [LEGACY] V2 Overdamped Controller
add_executable(controller_v2_overdamped src/controller_v2_overdamped.cpp)
target_link_libraries(controller_v2_overdamped ${RTDE_LIBS})

# [LEGACY] Simple Mass-Spring-Damper
add_executable(simple_controller src/simple_controller.cpp)
target_link_libraries(simple_controller ${RTDE_LIBS})

# ==========================================
# FINAL IMPEDANCE CONTROL EXECUTABLES
# ==========================================
add_executable(impedance_controller src/impedance_controller.cpp)
target_link_libraries(impedance_controller ${RTDE_LIBS})

add_executable(impedance_auto_test src/impedance_auto_test.cpp)
target_link_libraries(impedance_auto_test ${RTDE_LIBS})


# --- B. VERIFICATION SUITE (Phases 1-7) ---

# [PHASE 1] Connection & Telemetry
add_executable(test_1_telemetry src/tests/test_1_telemetry.cpp)
target_link_libraries(test_1_telemetry ${RTDE_LIBS})

# [PHASE 2] Sensor Zeroing
add_executable(test_2_sensor_zero src/tests/test_2_sensor_zero.cpp)
target_link_libraries(test_2_sensor_zero ${RTDE_LIBS})

# [PHASE 3] Admittance Logic
add_executable(test_3_admittance_logic src/tests/test_3_admittance_logic.cpp)
target_link_libraries(test_3_admittance_logic ${RTDE_LIBS})

# [PHASE 4] Coordinate Mapping
add_executable(test_4_coordinate_mapping src/tests/test_4_coordinate_mapping.cpp)
target_link_libraries(test_4_coordinate_mapping ${RTDE_LIBS})

# [PHASE 5] Gravity Drift Check
add_executable(test_5_gravity_compensation src/tests/test_5_gravity_compensation.cpp)
target_link_libraries(test_5_gravity_compensation ${RTDE_LIBS})

# [PHASE 6] Auto Gravity Check
add_executable(test_6_gravity_closure src/tests/test_6_gravity_closure.cpp)
target_link_libraries(test_6_gravity_closure ${RTDE_LIBS})

# [PHASE 7] Hardware Force Logic Reset (The Fixer)
add_executable(test_7_force_reset src/tests/test_7_force_reset.cpp)
target_link_libraries(test_7_force_reset ${RTDE_LIBS})

add_executable(spiral_search_test src/tests/spiral_search_test.cpp)
target_link_libraries(spiral_search_test PRIVATE ur_rtde::rtde)
target_include_directories(spiral_search_test PRIVATE include ${EIGEN3_INCLUDE_DIR})

# --- C. UTILITIES ---

# Virtual Spring Test
add_executable(test_drag_and_return src/tests/test_drag_and_return.cpp)
target_link_libraries(test_drag_and_return ${RTDE_LIBS})

# Simulation
add_executable(test_complex_simulation src/tests/test_complex_simulation.cpp)
target_link_libraries(test_complex_simulation ${RTDE_LIBS})

# Tuning
add_executable(test_parameter_tuning src/tests/test_parameter_tuning.cpp)
target_link_libraries(test_parameter_tuning ${RTDE_LIBS})

# Benchmark
add_executable(servo_l_benchmark src/servo_l_benchmark.cpp)
target_link_libraries(servo_l_benchmark ${RTDE_LIBS})

add_executable(ur16e_spiral_insertion src/ur16e_spiral_insertion.cpp)
target_link_libraries(ur16e_spiral_insertion PRIVATE ur_rtde::rtde)
target_include_directories(ur16e_spiral_insertion PRIVATE include ${EIGEN3_INCLUDE_DIR})


#add_executable(step1_probe_press src/steps/step1_probe_press.cpp)
#target_link_libraries(step1_probe_press PRIVATE ur_rtde::rtde)
#target_include_directories(step1_probe_press PRIVATE include ${EIGEN3_INCLUDE_DIR})
#compliant_trajectory_tracking.cpp

add_executable(compliant_trajectory_tracking src/compliant_trajectory_tracking.cpp)
target_link_libraries(compliant_trajectory_tracking ${RTDE_LIBS})

add_executable(pure_elastic_trajectory_tracking src/pure_elastic_trajectory_tracking.cpp)
target_link_libraries(pure_elastic_trajectory_tracking ${RTDE_LIBS})

add_executable(experiment0_zeroing src/experiment0_zeroing.cpp)
# 注意这里：把 ur_rtde 改成了 ur_rtde::rtde
target_link_libraries(experiment0_zeroing ${catkin_LIBRARIES} ur_rtde::rtde)

# [EXP 1] 6D Impedance Precision Benchmark
# [EXP 1] 6D Impedance Precision Benchmark
# 修改点：确保路径指向 src/experiment1_benchmark.cpp
add_executable(experiment1_benchmark src/experiment1_benchmark.cpp)

# 确保链接了 catkin_LIBRARIES 以获得 ROS 相关支持，以及 ur_rtde
target_link_libraries(experiment1_benchmark 
    ${catkin_LIBRARIES} 
    ur_rtde::rtde 
    Threads::Threads
)

# 确保包含头文件目录
target_include_directories(experiment1_benchmark PRIVATE include ${EIGEN3_INCLUDE_DIR})

# [EXP 2] PBIC Peg-in-Hole Assembly
add_executable(experiment2 src/experiment2.cpp)
target_link_libraries(experiment2 
    ${catkin_LIBRARIES} 
    ur_rtde::rtde 
    Threads::Threads
)
target_include_directories(experiment2 PRIVATE include ${EIGEN3_INCLUDE_DIR})
