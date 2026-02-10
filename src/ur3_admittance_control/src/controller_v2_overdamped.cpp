/**
 * ================================================================================================
 * PROJECT: UR3 6-DOF IMPEDANCE - OVERDAMPED & Z-AXIS FIX (V24)
 * AUTHOR:  Yu Zhenhao
 * DATE:    2026-02-10
 * * * * PROBLEM: Oscillation & Weird Z-axis return path.
 * * * DIAGNOSIS: 
 * 1. "Critical Damping" is theoretically perfect but oscillates due to 8ms loop latency.
 * 2. Z-axis fights gravity directly, causing it to "spring back" faster than X/Y, creating curved paths.
 * * * * SOLUTION (V24):
 * 1. OVER-DAMPING: Set Damping (B) to 2.0x Critical Value. Moves like in honey (Stable).
 * 2. Z-AXIS DECOUPLING: Z-axis gets 20% more damping to counteract gravity acceleration.
 * 3. VELOCITY FILTER: Added a Low-Pass Filter (LPF) to smooth out jerky calculations.
 * * * * TUNING:
 * - Mass (M) = 20.0
 * - Stiffness (K) = 50.0 (Very Soft Spring)
 * - Critical B = 2*sqrt(20*50) = 63.2
 * - ACTUAL B USED = 120.0 (Over-damped Ratio ~2.0) -> NO OSCILLATION ALLOWED.
 * ================================================================================================
 */

#include "UR3Transport.hpp"
#include "TaskJointMapping.hpp"
#include "UR3Kinematics.hpp"
#include "FramesMath.hpp"
#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <csignal>
#include <atomic>

using namespace ur_rtde;

std::atomic<bool> g_running(true);
void signal_handler(int signum) {
    g_running = false;
    std::cout << "\n[STOP] Signal Caught!\n";
}

struct Config {
    // --- [LINEAR PHYSICS] Overdamped for Stability ---
    double M_pos = 20.0;     // High Inertia
    double K_pos = 50.0;     // Soft Spring (Easy to push, gentle return)
    
    // Base Damping (XY Axes)
    // Critical = 63.2. We use 120.0 to force Over-damping.
    double B_pos_xy = 120.0;     
    
    // [FIX] Z-Axis Specific Damping
    // Gravity makes Z return faster. We add extra damping to sync it with XY.
    double B_pos_z  = 140.0; 

    // Deadzones
    double deadzone_force = 15.0; // 15N

    // --- [ROTATIONAL PHYSICS] ---
    double M_rot = 2.0;      
    double K_rot = 10.0;     
    double B_rot = 15.0;     // Overdamped rotation
    double deadzone_torque = 1.5; 

    // --- [VELOCITY FILTER] ---
    // 0.1 = Very smooth (lots of filtering), 1.0 = Raw signal (Jerky)
    double filter_alpha = 0.2; 

    // --- Safety ---
    double max_lin_speed = 0.4;   // Slowed down for safety
    double max_rot_speed = 0.8;   
    double workspace_limit = 0.30;
    
    // Trajectory Following Gain
    double correction_gain = 0.3; 
};

const double DT = 0.008; 

// --- Helper Functions ---
Eigen::Quaterniond rotVecToQuat(const Eigen::Vector3d& rot_vec) {
    double angle = rot_vec.norm();
    if (angle < 1e-6) return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec.normalized()));
}

Eigen::Quaterniond integrateQuat(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_q(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_q * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

void calibrate_bias(RTDEReceiveInterface& rtde_rx, Eigen::Vector3d& f_bias, Eigen::Vector3d& t_bias) {
    std::cout << "[INIT] Calibrating Sensor (HOLD STILL for 2 sec)..." << std::endl;
    Eigen::Vector3d f_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d t_sum = Eigen::Vector3d::Zero();
    int samples = 250; // Increased to 2s for better Z-axis stability
    for (int i = 0; i < samples; ++i) {
        std::vector<double> ft = rtde_rx.getActualTCPForce();
        f_sum += Eigen::Vector3d(ft[0], ft[1], ft[2]);
        t_sum += Eigen::Vector3d(ft[3], ft[4], ft[5]);
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
    f_bias = f_sum / samples;
    t_bias = t_sum / samples;
    std::cout << "[INIT] Bias F: " << f_bias.norm() << "N | T: " << t_bias.norm() << "Nm" << std::endl;
}

int main() {
    std::string ip = "192.168.7.50";
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);
        Config cfg;

        std::cout << ">>> V24: OVERDAMPED & Z-AXIS FIXED <<<" << std::endl;
        
        // 1. Calibration
        Eigen::Vector3d F_bias, T_bias;
        calibrate_bias(rtde_rx, F_bias, T_bias);

        // 2. Init State
        std::vector<double> start_tcp = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d p_virt = p_home;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_lin_filtered = Eigen::Vector3d::Zero(); // For smoothing
        
        Eigen::Vector3d rot_start(start_tcp[3], start_tcp[4], start_tcp[5]);
        Eigen::Quaterniond q_home = rotVecToQuat(rot_start);
        Eigen::Quaterniond q_virt = q_home;
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();

        std::cout << ">>> SYSTEM READY. <<<" << std::endl;

        while (g_running) {
            auto t_start = std::chrono::steady_clock::now();

            // A. Inputs
            std::vector<double> raw_ft = rtde_rx.getActualTCPForce();
            std::vector<double> actual_q = rtde_rx.getActualQ();
            std::vector<double> tcp = rtde_rx.getActualTCPPose();
            
            Eigen::Vector3d p_real(tcp[0], tcp[1], tcp[2]);
            Eigen::Quaterniond q_real = rotVecToQuat(Eigen::Vector3d(tcp[3], tcp[4], tcp[5]));

            // B. Force Processing
            Eigen::Vector3d F_net = Eigen::Vector3d(raw_ft[0], raw_ft[1], raw_ft[2]) - F_bias;
            Eigen::Vector3d T_net = Eigen::Vector3d(raw_ft[3], raw_ft[4], raw_ft[5]) - T_bias;

            // Deadzones
            double F_mag = F_net.norm();
            Eigen::Vector3d F_active = Eigen::Vector3d::Zero();
            if (F_mag > cfg.deadzone_force) F_active = F_net.normalized() * (F_mag - cfg.deadzone_force);

            double T_mag = T_net.norm();
            Eigen::Vector3d T_active = Eigen::Vector3d::Zero();
            if (T_mag > cfg.deadzone_torque) T_active = T_net.normalized() * (T_mag - cfg.deadzone_torque);

            // C. Physics Engine (Decoupled XYZ)
            Eigen::Vector3d F_spring = -cfg.K_pos * (p_virt - p_home);
            
            // [CRITICAL FIX] Separate Damping for Z-axis
            Eigen::Vector3d F_damp;
            F_damp.x() = -cfg.B_pos_xy * v_lin.x();
            F_damp.y() = -cfg.B_pos_xy * v_lin.y();
            F_damp.z() = -cfg.B_pos_z  * v_lin.z(); // Higher damping for Z

            Eigen::Vector3d acc_lin = (F_active + F_spring + F_damp) / cfg.M_pos;
            
            // Integrate Velocity
            Eigen::Vector3d v_new = v_lin + acc_lin * DT;

            // [CRITICAL FIX] Low-Pass Velocity Filter (Anti-Jitter)
            // v_filtered = alpha * v_new + (1-alpha) * v_old
            v_lin = cfg.filter_alpha * v_new + (1.0 - cfg.filter_alpha) * v_lin;
            
            // Integrate Position
            p_virt += v_lin * DT;

            // Rotational Physics
            Eigen::Quaterniond q_diff = q_home * q_virt.inverse();
            Eigen::AngleAxisd aa(q_diff);
            double angle = aa.angle();
            if (angle > M_PI) angle -= 2*M_PI; else if (angle < -M_PI) angle += 2*M_PI;
            
            Eigen::Vector3d T_spring = cfg.K_rot * (aa.axis() * angle); 
            Eigen::Vector3d T_damp   = -cfg.B_rot * w_ang;
            Eigen::Vector3d acc_rot = (T_active + T_spring + T_damp) / cfg.M_rot;
            w_ang += acc_rot * DT;
            q_virt = integrateQuat(q_virt, w_ang, DT);

            // Safety Limits (Workspace)
            if ((p_virt - p_home).norm() > cfg.workspace_limit) {
                p_virt = p_home + (p_virt - p_home).normalized() * cfg.workspace_limit;
                v_lin.setZero(); // Kill speed at wall
            }

            // D. Command Generation (Filtered)
            Eigen::VectorXd qd_cmd = Eigen::VectorXd::Zero(6);
            
            // Command Deadband: If extremely close to home and slow, stop.
            bool near_home = (p_virt - p_home).norm() < 0.001;
            bool slow_speed = v_lin.norm() < 0.005;

            if (near_home && slow_speed && F_active.norm() < 0.1) {
                // Hard Stop
                v_lin.setZero();
                p_virt = p_home;
                qd_cmd.setZero();
            } else {
                // Motion
                Eigen::Vector3d v_cart = v_lin + cfg.correction_gain * (p_virt - p_real);
                
                Eigen::Quaterniond q_err_real = q_virt * q_real.inverse();
                Eigen::AngleAxisd aa_real(q_err_real);
                double ang_real = aa_real.angle();
                if (ang_real > M_PI) ang_real -= 2*M_PI; else if (ang_real < -M_PI) ang_real += 2*M_PI;
                Eigen::Vector3d w_cart = w_ang + cfg.correction_gain * (aa_real.axis() * ang_real);

                Eigen::VectorXd twist(6);
                twist << v_cart.x(), v_cart.y(), v_cart.z(), w_cart.x(), w_cart.y(), w_cart.z();
                Eigen::MatrixXd J = UR3Kinematics::getJacobian(actual_q);
                qd_cmd = TaskJointMapping::mapTwistToJointVel(J, twist);
            }

            // E. Execute
            std::vector<double> speed_vec(6);
            for(int i=0; i<6; ++i) {
                double val = qd_cmd(i);
                if (std::abs(val) > 2.0) val = (val > 0 ? 2.0 : -2.0);
                speed_vec[i] = val;
            }
            rtde_tx.speedJ(speed_vec, 1.5, DT); // Lower accel limit for smoothness

            // F. Log
            static int c = 0;
            if (++c > 25) {
                std::cout << "\rF: " << std::fixed << std::setprecision(1) << F_active.norm() 
                          << "N | Z-Damp: " << cfg.B_pos_z 
                          << " | " << (near_home ? "[HOME]" : "MOVING") << "   " << std::flush;
                c = 0;
            }

            std::this_thread::sleep_until(t_start + std::chrono::milliseconds(8));
        }

        rtde_tx.speedStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "ERROR: " << e.what() << std::endl;
    }
    return 0;
}

/*

cd ~/artc_robotics_ws/build
cmake ../src/ur3_admittance_control
make controller_v2_overdamped
./controller_v2_overdamped

*/