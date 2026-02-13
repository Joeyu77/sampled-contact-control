#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <vector>
#include <iomanip>
#include <Eigen/Dense>
#include <thread>

using namespace ur_rtde;

/**
 * @brief Phase 4: Virtual Force Injection Test.
 * Automatically verifies the Rotation Matrix logic by simulating a Tool-Z force
 * and checking its mapping to the Base frame at different orientations.
 */

Eigen::Matrix3d rvToMatrix(const std::vector<double>& rv) {
    double angle = std::sqrt(rv[0]*rv[0] + rv[1]*rv[1] + rv[2]*rv[2]);
    if (angle < 1e-6) return Eigen::Matrix3d::Identity();
    Eigen::Vector3d axis(rv[0]/angle, rv[1]/angle, rv[2]/angle);
    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

int main() {
    std::string robot_ip = "192.168.7.10";
    try {
        RTDEReceiveInterface rtde_rx(robot_ip);
        RTDEControlInterface rtde_tx(robot_ip);

        std::cout << "=== Phase 4: Virtual Injection Mapping Test ===" << std::endl;

        // Poses to check
        std::vector<double> pose_A = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0};   // Flange horizontal
        std::vector<double> pose_B = {0.0, -1.57, 1.57, -1.57, 0.0, 0.0};    // Flange vertical (90 deg tilt)

        auto verify_mapping = [&](const std::string& name, const std::vector<double>& joints) {
            std::cout << "\n[MOVING] Testing orientation: " << name << "..." << std::endl;
            rtde_tx.moveJ(joints, 0.4, 0.4);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            // 1. Get current pose to extract Rotation
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            Eigen::Matrix3d R = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});

            // 2. INJECT VIRTUAL FORCE: Simulate 10N along Tool-Z axis
            Eigen::Vector3d F_tool_virtual(0, 0, 10.0); 
            
            // 3. APPLY TRANSFORMATION
            Eigen::Vector3d F_base_calculated = R * F_tool_virtual;

            std::cout << "  Simulated Tool-Z Force: 10.0 N" << std::endl;
            std::cout << "  Calculated Base Force: [ " 
                      << std::fixed << std::setprecision(3)
                      << F_base_calculated.x() << ", " 
                      << F_base_calculated.y() << ", " 
                      << F_base_calculated.z() << " ]" << std::endl;
            
            return F_base_calculated;
        };

        Eigen::Vector3d resA = verify_mapping("Pose A", pose_A);
        Eigen::Vector3d resB = verify_mapping("Pose B", pose_B);

        std::cout << "\n=== Logic Verification Result ===" << std::endl;
        // In Pose A (default home), Tool-Z should align with Base-Z
        // In Pose B (tilted), Tool-Z should align with Base-X or Y
        if (std::abs(resA.z()) > 9.0 && std::abs(resB.z()) < 1.0) {
            std::cout << "[PASS] Coordinate transformation logic is mathematically sound." << std::endl;
        } else {
            std::cout << "[FAIL] Mapping logic error. Check Rotation Matrix multiplication order." << std::endl;
        }

    } catch (std::exception& e) {
        std::cerr << "Fatal Error: " << e.what() << std::endl;
    }
    return 0;
}