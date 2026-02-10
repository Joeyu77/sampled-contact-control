/**
 * ================================================================================================
 * PROJECT: UR3 6-DOF ADMITTANCE CONTROLLER
 * AUTHOR:  Yu Zhenhao (Artc Robotics)
 * DATE:    2026-02-05
 * * DESCRIPTION:
 * This is the main production controller for the UR3 robot. It implements a Mass-Spring-Damper
 * system in Cartesian space using the RTDE interface (125Hz).
 * * BEHAVIOR:
 * - The robot holds a "Home" position via a virtual spring.
 * - External forces (detected via internal joint torque estimation) cause the robot to move 
 * compliantly (Admittance).
 * - When external force is removed, the robot automatically returns to Home with high precision.
 * - Includes robust safety features: Velocity clamping, Force deadzone, and Singularity protection.
 * * TUNING (GOLDEN PARAMETERS):
 * - Mass (M): 8.0 kg       -> Provides inertia/stability.
 * - Damping (B): 80.0 Ns/m -> Overdamped system. Absorbs shock, prevents oscillation/overshoot.
 * - Stiffness (K): 200 N/m -> Strong spring for centering.
 * - Integral (Ki): 100.0   -> Eliminates steady-state error (<0.1mm).
 * ================================================================================================
 */

#include "UR3Transport.hpp"
#include "TaskJointMapping.hpp"
#include "UR3Kinematics.hpp"
#include "FramesMath.hpp"
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <numeric> // For std::accumulate

// ==========================================
// 1. CONFIGURATION & TUNING
// ==========================================
struct ControllerConfig {
    // --- Admittance Dynamics (The Physics) ---
    double M = 8.0;     // Mass (Inertia)
    double B = 80.0;    // Damping (Shock Absorber) - Crucial for stability!
    double K = 200.0;   // Stiffness (Spring Constant)
    double Ki = 100.0;  // Integral Gain (Precision)

    // --- Rotational Dynamics ---
    double M_rot = 0.8; 
    double B_rot = 5.0; 
    double K_rot = 20.0;

    // --- Safety Limits ---
    double max_linear_vel = 0.25;  // 25 cm/s (Physical Speed Limit)
    double max_pos_error = 0.30;   // 30 cm (Max displacement from Home)
    
    // --- Sensor Processing ---
    double force_deadzone = 5.0;   // 5.0 N (Ignore forces below this to prevent drift)
    double torque_deadzone = 1.0;  // 1.0 Nm
};

const double DT = 0.008; // 125Hz Control Loop

// ==========================================
// 2. HELPER FUNCTIONS
// ==========================================

// Quaternion Integration: Updates orientation based on angular velocity
Eigen::Quaterniond integrateQuaternion(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_quat(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_quat * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

// Deadzone Filter: Ignores noise below threshold
double apply_deadzone(double value, double threshold) {
    if (std::abs(value) < threshold) return 0.0;
    return (value > 0) ? (value - threshold) : (value + threshold);
}

// ==========================================
// 3. MAIN CONTROLLER CLASS
// ==========================================
class AdmittanceController {
public:
    AdmittanceController(std::string ip) 
        : rtde_receive_(ip), rtde_control_(ip), ip_(ip) {
        config_ = ControllerConfig();
    }

    void run() {
        try {
            std::cout << ">>> CONNECTED TO UR3 (" << ip_ << ") <<<" << std::endl;

            // --- Step 1: Initialization & Tare Sensor ---
            // We must determine the "Zero" force level (gravity/mounting bias)
            std::cout << "[INIT] Taring Force Sensor (Hold still for 2s)..." << std::endl;
            Eigen::VectorXd force_bias = tare_sensor(2.0);
            std::cout << "[INIT] Sensor Tared. Bias: " << force_bias.head<3>().transpose() << std::endl;

            // --- Step 2: Record Home Position ---
            std::vector<double> start_tcp = rtde_receive_.getActualTCPPose();
            std::vector<double> start_q = rtde_receive_.getActualQ();
            
            // Define Home Pose (Target)
            Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
            Eigen::Vector3d rot_vec(start_tcp[3], start_tcp[4], start_tcp[5]);
            double angle = rot_vec.norm();
            Eigen::Quaterniond q_home = (angle < 1e-6) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec.normalized()));

            std::cout << "[READY] Home Position Recorded. Controller Active!" << std::endl;
            std::cout << "        You can now push the robot manually." << std::endl;

            // --- Step 3: Initialize Virtual Model ---
            Eigen::Vector3d p_virt = p_home;
            Eigen::Quaterniond q_virt = q_home;
            Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
            Eigen::Vector3d v_ang = Eigen::Vector3d::Zero();
            Eigen::Vector3d error_sum = Eigen::Vector3d::Zero();

            // --- Step 4: Real-Time Loop ---
            auto last_log_time = std::chrono::steady_clock::now();

            while (true) {
                // A. Read Robot State
                std::vector<double> actual_tcp = rtde_receive_.getActualTCPPose();
                std::vector<double> actual_q = rtde_receive_.getActualQ();
                std::vector<double> raw_force = rtde_receive_.getActualTCPForce();

                Eigen::Vector3d p_real(actual_tcp[0], actual_tcp[1], actual_tcp[2]);
                
                // B. Process Forces (Input)
                // Subtract bias and apply deadzone
                Eigen::Vector3d F_ext, T_ext;
                for(int i=0; i<3; ++i) F_ext[i] = apply_deadzone(raw_force[i] - force_bias[i], config_.force_deadzone);
                for(int i=0; i<3; ++i) T_ext[i] = apply_deadzone(raw_force[i+3] - force_bias[i+3], config_.torque_deadzone);

                // C. Admittance Dynamics (The Physics Engine)
                // 1. Calculate Position Error
                Eigen::Vector3d err_lin = p_virt - p_home;

                // 2. Integral Action (Anti-Windup)
                // Only integrate when close to home to fix final precision, 
                // and clear it if user pushes far away.
                if (err_lin.norm() < 0.02 && F_ext.norm() < 1.0) { 
                    error_sum += err_lin * DT;
                } else if (err_lin.norm() > 0.05) {
                    error_sum.setZero(); // Reset integral if moved far
                }
                
                // Clamp Integral limit
                double int_limit = 10.0 / config_.Ki;
                if (error_sum.norm() > int_limit) error_sum = error_sum.normalized() * int_limit;

                // 3. Compute Virtual Acceleration
                // M*a = F_ext - K*x - B*v - Ki*sum
                Eigen::Vector3d f_spring = -config_.K * err_lin;
                Eigen::Vector3d f_damping = -config_.B * v_lin;
                Eigen::Vector3d f_integral = -config_.Ki * error_sum;

                Eigen::Vector3d a_lin = (F_ext + f_spring + f_damping + f_integral) / config_.M;
                
                // 4. Integrate to Velocity
                v_lin += a_lin * DT;

                // 5. Safety: Velocity Clamping
                // Prevents the robot from moving dangerously fast
                if (v_lin.norm() > config_.max_linear_vel) {
                    v_lin = v_lin.normalized() * config_.max_linear_vel;
                }

                // 6. Integrate to Position
                p_virt += v_lin * DT;

                // 7. Safety: Workspace Limits
                // Prevent robot from running away too far
                if ((p_virt - p_home).norm() > config_.max_pos_error) {
                    v_lin.setZero(); // Stop movement
                    // Clamp position to boundary sphere
                    p_virt = p_home + (p_virt - p_home).normalized() * config_.max_pos_error;
                }

                // D. Rotational Dynamics (Similar logic)
                Eigen::Quaterniond q_rel = q_virt * q_home.inverse();
                Eigen::AngleAxisd aa(q_rel);
                double angle_err = aa.angle();
                // Normalize angle to [-pi, pi]
                if (angle_err > M_PI) angle_err -= 2*M_PI;
                if (angle_err < -M_PI) angle_err += 2*M_PI;
                Eigen::Vector3d err_rot = aa.axis() * angle_err;

                Eigen::Vector3d alpha_rot = (T_ext - config_.K_rot * err_rot - config_.B_rot * v_ang) / config_.M_rot;
                v_ang += alpha_rot * DT;
                q_virt = integrateQuaternion(q_virt, v_ang, DT);

                // E. Motion Control (Drift Correction)
                // Real robot must follow virtual model.
                // Drift Gain = 1.0 (Robust setting for stability)
                Eigen::Vector3d drift = p_virt - p_real;
                Eigen::VectorXd twist_cmd(6);
                twist_cmd.head<3>() = v_lin + 1.0 * drift; 
                twist_cmd.tail<3>() = v_ang;

                // F. Inverse Kinematics (Jacobian)
                Eigen::MatrixXd J = UR3Kinematics::getJacobian(actual_q);
                Eigen::VectorXd qd_eigen = TaskJointMapping::mapTwistToJointVel(J, twist_cmd);

                // G. Joint Velocity Safety Clamp
                std::vector<double> qd_vec(6);
                for(int i=0; i<6; ++i) {
                    // 1.5 rad/s is a safe upper limit for standard operation
                    if (std::abs(qd_eigen(i)) > 1.5) qd_eigen(i) = (qd_eigen(i)>0 ? 1.5 : -1.5);
                    qd_vec[i] = qd_eigen(i);
                }

                // H. Send Command to Robot
                rtde_control_.speedJ(qd_vec, 0.5, DT);

                // I. Logging (Every 1.0 second)
                auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration<double>(now - last_log_time).count() >= 1.0) {
                    double dist = (p_real - p_home).norm() * 1000.0;
                    double force_mag = F_ext.norm();
                    
                    std::cout << std::fixed << std::setprecision(1)
                              << "[STATUS] Force In: " << force_mag << " N | "
                              << "Dist from Home: " << dist << " mm | ";
                    
                    if (force_mag > 0.1) std::cout << "Action: USER PUSHING";
                    else if (dist > 1.0) std::cout << "Action: RETURNING";
                    else std::cout << "Action: HOLDING";
                    
                    std::cout << std::endl;
                    last_log_time = now;
                }

                // Maintain loop rate
                std::this_thread::sleep_for(std::chrono::milliseconds(8));
            }

        } catch (const std::exception& e) {
            std::cerr << "[CRITICAL ERROR] " << e.what() << std::endl;
            std::cerr << "Stopping robot..." << std::endl;
            rtde_control_.speedStop();
            rtde_control_.stopScript();
        }
    }

private:
    ur_rtde::RTDEReceiveInterface rtde_receive_;
    ur_rtde::RTDEControlInterface rtde_control_;
    std::string ip_;
    ControllerConfig config_;

    // Calculate sensor bias by averaging for `duration` seconds
    Eigen::VectorXd tare_sensor(double duration) {
        int samples = 0;
        Eigen::VectorXd bias_sum = Eigen::VectorXd::Zero(6);
        auto start = std::chrono::steady_clock::now();

        while (true) {
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - start).count() > duration) break;

            std::vector<double> f = rtde_receive_.getActualTCPForce();
            for(int i=0; i<6; ++i) bias_sum(i) += f[i];
            samples++;
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        return bias_sum / samples;
    }
};

// ==========================================
// 4. ENTRY POINT
// ==========================================
int main() {
    // Disable output buffering for real-time logging
    std::setvbuf(stdout, NULL, _IONBF, 0);

    // Run Controller
    AdmittanceController controller("192.168.7.50");
    controller.run();

    return 0;
}零力漂移

/*

cd ~/artc_robotics_ws/build
make simple_controller
./simple_controller

*/