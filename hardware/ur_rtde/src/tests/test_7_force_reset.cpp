#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <vector>
#include <cmath>
#include <thread>
#include <iomanip>
#include <Eigen/Dense>

using namespace ur_rtde;

/**
 * @brief Phase 7: Hardware Force Logic Reset & Mechanical Check.
 * FORCESETS Payload to 0.0 to eliminate internal controller conflicts.
 */

// --- Math Helpers ---
Eigen::Matrix3d rvToMatrix(const std::vector<double>& rv) {
    double angle = std::sqrt(rv[0]*rv[0] + rv[1]*rv[1] + rv[2]*rv[2]);
    if (angle < 1e-6) return Eigen::Matrix3d::Identity();
    Eigen::Vector3d axis(rv[0]/angle, rv[1]/angle, rv[2]/angle);
    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

Eigen::Vector3d getStableForce(RTDEReceiveInterface& rtde_rx, int samples=30) {
    Eigen::Vector3d avg_f(0,0,0);
    for(int i=0; i<samples; ++i) {
        std::vector<double> f = rtde_rx.getActualTCPForce();
        avg_f += Eigen::Vector3d(f[0], f[1], f[2]);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return avg_f / samples;
}

int main() {
    const std::string robot_ip = "192.168.7.10";
    try {
        RTDEReceiveInterface rtde_rx(robot_ip);
        RTDEControlInterface rtde_tx(robot_ip);

        std::cout << "=== Phase 7: Hardware Force Logic Reset ===" << std::endl;

        // [CRITICAL] 强制覆盖 Payload 为 0.0
        // 如果这里跑完还是 11N，那就是螺丝拧太紧了！
        std::cout << "[SYSTEM] Forcing Payload to 0.0 kg, CoM [0,0,0]..." << std::endl;
        rtde_tx.setPayload(0.0, {0.0, 0.0, 0.0});
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // Step 1: 垂直归零 (Vertical Tare)
        std::vector<double> p_vert = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0};
        std::cout << "[STEP 1] Moving to Vertical Baseline..." << std::endl;
        rtde_tx.moveJ(p_vert, 0.5, 0.5);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        
        std::cout << "[ACTION] Taring sensor (Zeroing)..." << std::endl;
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // 记录垂直时的旋转矩阵 R_vert
        std::vector<double> pose_0 = rtde_rx.getActualTCPPose();
        Eigen::Matrix3d R_vert = rvToMatrix({pose_0[3], pose_0[4], pose_0[5]});

        // Step 2: 水平辨识真实质量 (Identify REAL Mass)
        std::vector<double> p_horiz = {0.0, -1.57, 1.57, -1.57, 0.0, 0.0};
        std::cout << "[STEP 2] Moving to Horizontal for ID..." << std::endl;
        rtde_tx.moveJ(p_horiz, 0.5, 0.5);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        Eigen::Vector3d f_horiz = getStableForce(rtde_rx);
        double mass = f_horiz.norm() / 9.81;
        
        std::cout << "   -> Force Measured (Horizontal): " << f_horiz.norm() << " N" << std::endl;
        std::cout << "   -> True Mass Identified: " << mass << " kg" << std::endl;

        // Step 3: 复杂姿态验证 (Complex Pose Verification)
        std::vector<double> p_test = {0.0, -1.57, 1.2, -1.2, -1.57, 1.0};
        std::cout << "[STEP 3] Moving to Complex Validation Pose..." << std::endl;
        rtde_tx.moveJ(p_test, 0.4, 0.4);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        std::vector<double> pose_test = rtde_rx.getActualTCPPose();
        Eigen::Vector3d f_measured = getStableForce(rtde_rx);
        Eigen::Matrix3d R_curr = rvToMatrix({pose_test[3], pose_test[4], pose_test[5]});

        // 预期重力变化 (Expected Delta)
        Eigen::Vector3d G_base(0, 0, -mass * 9.81); 
        Eigen::Vector3d F_expected = (R_curr.transpose() * G_base) - (R_vert.transpose() * G_base);
        
        double residual = (f_measured - F_expected).norm();

        std::cout << "\n=== DIAGNOSTIC REPORT ===" << std::endl;
        std::cout << "Measured: " << f_measured.transpose() << " N" << std::endl;
        std::cout << "Expected: " << F_expected.transpose() << " N" << std::endl;
        std::cout << "Residual: " << residual << " N" << std::endl;

        if (residual < 2.0) {
            std::cout << "[PASS] Problem Solved! It was a Payload Config conflict." << std::endl;
        } else {
            std::cout << "[FAIL] Still failing (Residual > 2N)." << std::endl;
            std::cout << "CRITICAL HARDWARE CHECK NEEDED:" << std::endl;
            std::cout << "1. Loosen the tool flange screws slightly." << std::endl;
            std::cout << "2. Check if screws are too long touching the sensor." << std::endl;
        }

    } catch (std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    }
    return 0;
}