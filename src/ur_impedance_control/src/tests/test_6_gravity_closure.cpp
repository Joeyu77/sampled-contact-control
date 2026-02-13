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
 * @brief Phase 6: Automated Gravity Compensation Verification
 * * Logic Flow:
 * 1. Move to Vertical Pose -> Zero Sensor (Tare).
 * 2. Move to Horizontal Pose -> Measure Force Drift.
 * 3. Calculate Mass from Drift.
 * 4. Move to Test Pose (45 deg) -> Predict Gravity -> Compare with Actual.
 * 5. JUDGEMENT: PASS if residual force < Threshold.
 */

// --- Math Helpers ---
Eigen::Matrix3d rvToMatrix(const std::vector<double>& rv) {
    double angle = std::sqrt(rv[0]*rv[0] + rv[1]*rv[1] + rv[2]*rv[2]);
    if (angle < 1e-6) return Eigen::Matrix3d::Identity();
    Eigen::Vector3d axis(rv[0]/angle, rv[1]/angle, rv[2]/angle);
    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

// Function to get average force over 'samples'
Eigen::Vector3d getStableForce(RTDEReceiveInterface& rtde_rx, int samples=20) {
    Eigen::Vector3d avg_f(0,0,0);
    for(int i=0; i<samples; ++i) {
        std::vector<double> f = rtde_rx.getActualTCPForce();
        avg_f += Eigen::Vector3d(f[0], f[1], f[2]);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return avg_f / samples;
}

int main() {
    // [CONFIG] Threshold for success (Newtons)
    // < 1.0N is excellent, < 2.0N is acceptable for heavy tools
    const double PASS_THRESHOLD = 1.5; 
    const std::string robot_ip = "192.168.7.10";

    try {
        RTDEReceiveInterface rtde_rx(robot_ip);
        RTDEControlInterface rtde_tx(robot_ip);

        std::cout << "============================================" << std::endl;
        std::cout << "   PHASE 6: AUTOMATED GRAVITY CHECK PRO     " << std::endl;
        std::cout << "============================================" << std::endl;

        // --- Step 1: Establish Baseline (Vertical) ---
        // Wrist pointing DOWN (Standard Home)
        std::vector<double> p_vert = {0.0, -1.57, 1.57, -1.57, -1.57, 0.0};
        
        std::cout << "[STEP 1] Moving to Vertical Baseline..." << std::endl;
        rtde_tx.moveJ(p_vert, 0.5, 0.5);
        std::this_thread::sleep_for(std::chrono::seconds(1));
        
        std::cout << "[ACTION] Taring sensor (Zeroing)..." << std::endl;
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // Capture Rotation Matrix at Tare Point (R_0)
        std::vector<double> pose_0 = rtde_rx.getActualTCPPose();
        Eigen::Matrix3d R_vert = rvToMatrix({pose_0[3], pose_0[4], pose_0[5]});

        // --- Step 2: Identify Mass (Horizontal) ---
        // Wrist pointing FORWARD (90 deg tilt)
        std::vector<double> p_horiz = {0.0, -1.57, 1.57, -1.57, 0.0, 0.0};

        std::cout << "[STEP 2] Moving to Horizontal for Identification..." << std::endl;
        rtde_tx.moveJ(p_horiz, 0.5, 0.5);
        std::this_thread::sleep_for(std::chrono::seconds(2)); // Wait for settle

        // Because we zeroed at Vertical, the reading at Horizontal is PURE gravity change.
        Eigen::Vector3d f_horiz = getStableForce(rtde_rx);
        
        // Calculate Mass: Magnitude of force drift / Gravity
        double calculated_mass = f_horiz.norm() / 9.81;
        
        std::cout << "   -> Force Drift detected: " << f_horiz.norm() << " N" << std::endl;
        std::cout << "   -> Calculated Payload Mass: " << std::fixed << std::setprecision(3) << calculated_mass << " kg" << std::endl;

        // --- Step 3: Verification (The Test Pose) ---
        // A complex pose (45 degrees tilt + rotation) to test the math
        std::vector<double> p_test = {0.0, -1.57, 1.2, -1.2, -1.57, 1.0};

        std::cout << "[STEP 3] Moving to Validation Pose (Complex Angle)..." << std::endl;
        rtde_tx.moveJ(p_test, 0.4, 0.4);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        // Get actual measurements
        std::vector<double> pose_test = rtde_rx.getActualTCPPose();
        Eigen::Vector3d f_measured = getStableForce(rtde_rx);
        Eigen::Matrix3d R_current = rvToMatrix({pose_test[3], pose_test[4], pose_test[5]});

        // --- Step 4: The Math (Predict vs Actual) ---
        // Gravity Vector in Base Frame (Always -Z)
        Eigen::Vector3d G_base(0, 0, -calculated_mass * 9.81);

        // We zeroed at R_vert. So the "Force" we see is the change in gravity projection.
        // F_expected = (R_current^T * G_base) - (R_vert^T * G_base)
        Eigen::Vector3d F_gravity_current = R_current.transpose() * G_base;
        Eigen::Vector3d F_gravity_ref   = R_vert.transpose() * G_base;
        
        // This is what the sensor SHOULD read if it's only gravity
        Eigen::Vector3d F_expected = F_gravity_current - F_gravity_ref;

        // Residual = |Measured - Expected|
        double residual = (f_measured - F_expected).norm();

        // --- Step 5: Final Report ---
        std::cout << "\n================ RESULT ================" << std::endl;
        std::cout << "Measured Force: " << f_measured.transpose() << " N" << std::endl;
        std::cout << "Expected Force: " << F_expected.transpose() << " N (Pure Gravity)" << std::endl;
        std::cout << "Residual Force: " << residual << " N (Error)" << std::endl;
        std::cout << "----------------------------------------" << std::endl;

        if (residual < PASS_THRESHOLD) {
            std::cout << "[ PASS ] COMPENSATION SUCCESSFUL!" << std::endl;
            std::cout << "System is ready for 6D Impedance Control." << std::endl;
            return 0; // Exit Code 0 = Success
        } else {
            std::cout << "[ FAIL ] RESIDUAL TOO HIGH (> " << PASS_THRESHOLD << "N)" << std::endl;
            std::cout << "Check: 1. Cable tension? 2. Loose tool? 3. CoM offset?" << std::endl;
            return 1; // Exit Code 1 = Fail
        }

    } catch (std::exception& e) {
        std::cerr << "CRITICAL ERROR: " << e.what() << std::endl;
        return -1;
    }
}