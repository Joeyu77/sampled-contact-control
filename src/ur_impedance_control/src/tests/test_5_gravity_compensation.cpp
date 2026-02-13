#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <vector>
#include <iomanip>
#include <Eigen/Dense>
#include <thread>

/**
 * @brief Phase 5: Dynamic Gravity Bias Verification.
 * Purpose: Observe how the Force reading drifts as the robot rotates,
 * and verify if the Base_Fz stays consistent (representing constant gravity).
 */
using namespace ur_rtde;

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

        std::cout << "=== Phase 5: Dynamic Gravity Bias Test ===" << std::endl;
        std::cout << "[SYSTEM] Taring sensor at current pose..." << std::endl;
        rtde_tx.zeroFtSensor(); // 初始位姿清零
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 定义两个姿态：A (垂直向上/下), B (倾斜 45 度)
        std::vector<double> pose_A = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0}; 
        std::vector<double> pose_B = {0.0, -1.57, 1.57, -0.80, -1.57, 0.0}; 

        auto observe_drift = [&](const std::string& name, const std::vector<double>& joints) {
            std::cout << "\n[MOVING] Moving to " << name << "..." << std::endl;
            rtde_tx.moveJ(joints, 0.3, 0.3);
            std::this_thread::sleep_for(std::chrono::seconds(2));

            std::vector<double> f_raw = rtde_rx.getActualTCPForce();
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            Eigen::Matrix3d R = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
            
            // 转换为 Base 坐标系下的力
            Eigen::Vector3d F_base = R * Eigen::Vector3d(f_raw[0], f_raw[1], f_raw[2]);

            std::cout << "  Tool Force (Raw): [ " << f_raw[0] << ", " << f_raw[1] << ", " << f_raw[2] << " ]" << std::endl;
            std::cout << "  Base Force (Calc): [ " << F_base.x() << ", " << F_base.y() << ", " << F_base.z() << " ]" << std::endl;
            return F_base;
        };

        Eigen::Vector3d resA = observe_drift("Pose A (Initial)", pose_A);
        Eigen::Vector3d resB = observe_drift("Pose B (Tilted)", pose_B);

        std::cout << "\n=== Gravity Drift Analysis ===" << std::endl;
        double drift_magnitude = (resB - resA).norm();
        std::cout << "  Force Drift Magnitude: " << drift_magnitude << " N" << std::endl;

        if (drift_magnitude > 3.0) {
            std::cout << "[RESULT] ALERT: Significant gravity drift detected! Full 6D Impedance needs real-time payload compensation." << std::endl;
        } else {
            std::cout << "[RESULT] OK: Minimal drift. Tool is light or payload is well-set." << std::endl;
        }

    } catch (std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    }
    return 0;
}