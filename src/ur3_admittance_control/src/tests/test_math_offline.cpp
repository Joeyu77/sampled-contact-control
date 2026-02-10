#include "RobotState.hpp"
#include "FramesMath.hpp"
#include <iostream>
#include <vector>
#include <cmath>
#include <string>

/**
 * Phase 1: Offline Math Module Verification
 * Goal: Validate coordinate transformations and control logic without robot connection.
 * All logic must pass here, or the robot will move unpredictably.
 */

// Helper function to report test results
void assert_test(const std::string& test_name, bool condition) {
    if (condition) {
        std::cout << "[PASS] " << test_name << std::endl;
    } else {
        std::cout << "[FAIL] " << test_name << " <--- ERROR DETECTED!" << std::endl;
        exit(1); // Stop immediately if a fundamental math error occurs
    }
}

int main() {
    std::cout << "=== STARTING PHASE 1: MATHEMATICAL VERIFICATION ===\n" << std::endl;

    // --- TEST 1: Rotation Vector to Quaternion Conversion ---
    // Scenario: A 90-degree rotation (approx 1.5708 rad) around the Z-axis.
    // In UR format: [x, y, z, 0, 0, 1.570796]
    RobotState state;
    std::vector<double> ur_pose = {0.1, 0.2, 0.3, 0.0, 0.0, 1.570796};
    state.setTcpPoseFromUR(ur_pose);
    
    // Check Position Parsing
    assert_test("RobotState: Position X parsing", std::abs(state.tcp_pos.x() - 0.1) < 1e-5);

    // Check Orientation Parsing
    // For a 90 deg Z-rotation: w = cos(45 deg) = 0.7071, z = sin(45 deg) = 0.7071
    assert_test("RobotState: Orientation W-component", std::abs(state.tcp_quat.w() - 0.707106) < 1e-4);
    assert_test("RobotState: Orientation Z-component", std::abs(state.tcp_quat.z() - 0.707106) < 1e-4);


    // --- TEST 2: Control Error Polarity ---
    // Scenario: Target is 10cm ahead in X. Current position is origin.
    // Error should be positive to drive the robot forward.
    Eigen::Vector3d p_curr(0.0, 0.0, 0.0);
    Eigen::Vector3d p_target(0.1, 0.0, 0.0);
    Eigen::Quaterniond q_id = Eigen::Quaterniond::Identity();
    
    auto error_vector = FramesMath::computePoseError(p_curr, q_id, p_target, q_id);
    
    assert_test("FramesMath: Translation Error Polarity (X > 0)", error_vector(0) > 0.09);


    // --- TEST 3: Quaternion Double Cover (Stability) ---
    // Scenario: Same physical orientation, but different mathematical representation.
    // q1 = [1, 0, 0, 0], q2 = [-1, 0, 0, 0]. Error must be zero.
    Eigen::Quaterniond q_flipped(-1.0, 0.0, 0.0, 0.0);
    
    auto err_stability = FramesMath::computePoseError(p_curr, q_id, p_curr, q_flipped);
    
    assert_test("FramesMath: Quaternion Double-Cover Stability", err_stability.tail<3>().norm() < 1e-5);

    std::cout << "\n>>> PHASE 1 SUCCESS: All math modules are stable. <<<\n" << std::endl;
    return 0;
}