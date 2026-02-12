/**
 * ================================================================================================
 * PROJECT: UR3 ADMITTANCE V33 - SILKY & NO OVERSHOOT
 * AUTHOR:  Artc Robotics
 * * * * USER REQUEST:
 * "Fix overshoot. Make return slower and silky smooth."
 * * * * SOLUTION:
 * 1. HIGH DAMPING (B=350): Creates a "honey-like" viscosity. Natural, slow deceleration.
 * 2. SMART INTEGRAL: Only activates when robot is NEAR (<4cm) and SLOW. Prevents windup/overshoot.
 * 3. OUTPUT SMOOTHING: Adds a low-pass filter to velocity, removing any jerkiness.
 * 4. RETAINS: Noise filters (Alpha=0.05) and Deadzone (15N) for your specific hardware.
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
    std::cout << "\n[STOP] Stopping...\n";
}

struct Config {
    // --- PHYSICS PARAMETERS ---
    double M_pos = 15.0;     
    double K_pos = 100.0;     
    
    // [ADJUSTED] DAMPING (150 -> 350)
    // This is the key to "Slow & Silky". 
    // It physically limits the return speed and prevents bouncing.
    double B_pos_xy = 350.0;     
    double B_pos_z  = 380.0; 

    // --- NOISE HANDLING ---
    double deadzone_force = 15.0; 
    double filter_alpha = 0.05; // Keep heavy filter for input noise

    // --- PRECISION RETURN ---
    // [ADJUSTED] Lower Integral Gain (40 -> 25)
    // A gentle push at the end, not a shove.
    double Ki_pos = 25.0;    

    // Rotational
    double M_rot = 2.0;      
    double K_rot = 20.0;     
    double B_rot = 30.0;     
    double deadzone_torque = 2.0; 

    // Safety
    double max_lin_speed = 0.5;   
    double max_rot_speed = 1.0;   
    double workspace_limit = 0.35;
    
    double correction_gain = 0.5; 
};

const double DT = 0.008; 
const double LOOKAHEAD_TIME = 0.1; 
const double SERVO_GAIN = 300;     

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

int main() {
    std::string ip = "192.168.7.50";
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);
        Config cfg;

        std::cout << ">>> V33: SILKY SMOOTH & NO OVERSHOOT <<<" << std::endl;
        
        // 1. Bias Calibration
        std::cout << "[INIT] Calibrating Sensor Bias..." << std::endl;
        Eigen::Vector3d f_bias = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_bias = Eigen::Vector3d::Zero();
        for (int i = 0; i < 250; ++i) { 
            std::vector<double> ft = rtde_rx.getActualTCPForce();
            f_bias += Eigen::Vector3d(ft[0], ft[1], ft[2]);
            t_bias += Eigen::Vector3d(ft[3], ft[4], ft[5]);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        f_bias /= 250.0;
        t_bias /= 250.0;
        std::cout << "[INIT] Bias Captured." << std::endl;

        // Init State
        std::vector<double> start_tcp = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d p_virt = p_home;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_lin_smooth = Eigen::Vector3d::Zero(); // For output smoothing
        Eigen::Vector3d error_sum = Eigen::Vector3d::Zero();

        Eigen::Vector3d rot_start(start_tcp[3], start_tcp[4], start_tcp[5]);
        Eigen::Quaterniond q_home = rotVecToQuat(rot_start);
        Eigen::Quaterniond q_virt = q_home;
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();

        Eigen::Vector3d F_filtered = Eigen::Vector3d::Zero();
        Eigen::Vector3d T_filtered = Eigen::Vector3d::Zero();

        std::vector<double> current_q = rtde_rx.getActualQ();
        Eigen::VectorXd q_target_eigen = Eigen::Map<Eigen::VectorXd>(current_q.data(), 6);

        std::cout << ">>> READY. Push it. Return will be slow and linear. <<<" << std::endl;

        while (g_running) {
            auto t_start = std::chrono::steady_clock::now();

            // A. Inputs
            std::vector<double> raw_ft = rtde_rx.getActualTCPForce();
            std::vector<double> actual_q_vec = rtde_rx.getActualQ();
            std::vector<double> tcp = rtde_rx.getActualTCPPose();
            
            Eigen::Vector3d p_real(tcp[0], tcp[1], tcp[2]);
            Eigen::Quaterniond q_real = rotVecToQuat(Eigen::Vector3d(tcp[3], tcp[4], tcp[5]));
            
            // B. Signal Processing (Input Filter)
            Eigen::Vector3d F_raw(raw_ft[0], raw_ft[1], raw_ft[2]);
            Eigen::Vector3d T_raw(raw_ft[3], raw_ft[4], raw_ft[5]);

            F_filtered = cfg.filter_alpha * (F_raw - f_bias) + (1.0 - cfg.filter_alpha) * F_filtered;
            T_filtered = cfg.filter_alpha * (T_raw - t_bias) + (1.0 - cfg.filter_alpha) * T_filtered;

            Eigen::Vector3d F_active, T_active;
            bool user_pushing = false;

            if (F_filtered.norm() > cfg.deadzone_force) {
                F_active = F_filtered.normalized() * (F_filtered.norm() - cfg.deadzone_force);
                user_pushing = true;
            } else {
                F_active = Eigen::Vector3d::Zero();
            }

            if (T_filtered.norm() > cfg.deadzone_torque) {
                T_active = T_filtered.normalized() * (T_filtered.norm() - cfg.deadzone_torque);
            } else {
                T_active = Eigen::Vector3d::Zero();
            }

            // C. Physics Engine
            Eigen::Vector3d dist_err = p_virt - p_home;
            double dist_mag = dist_err.norm();
            double speed_mag = v_lin.norm();

            // ============================================================
            // SMART INTEGRAL (Stop-and-Push Logic)
            // ============================================================
            if (!user_pushing) {
                // Only integrate if:
                // 1. Close to home (< 4cm)
                // 2. Moving very slowly (< 1cm/s) -> Means spring force died out
                if (dist_mag < 0.04 && speed_mag < 0.01) {
                    error_sum += dist_err * DT;
                    // Cap at 20N (Just enough to break 15N deadzone + 5N margin)
                    if (error_sum.norm() > 0.8) error_sum = error_sum.normalized() * 0.8;
                } else {
                    // While moving back, integral is ZERO. 
                    // This prevents accumulating energy that causes overshoot.
                    error_sum.setZero();
                }
            } else {
                error_sum.setZero(); 
            }

            Eigen::Vector3d F_spring   = -cfg.K_pos * dist_err;
            Eigen::Vector3d F_integral = -cfg.Ki_pos * error_sum; 
            
            // High Damping (Natural braking)
            Eigen::Vector3d F_damp;
            F_damp.x() = -cfg.B_pos_xy * v_lin.x();
            F_damp.y() = -cfg.B_pos_xy * v_lin.y();
            F_damp.z() = -cfg.B_pos_z  * v_lin.z();

            Eigen::Vector3d acc_lin = (F_active + F_spring + F_damp + F_integral) / cfg.M_pos;
            Eigen::Vector3d v_target = v_lin + acc_lin * DT;
            
            // [REMOVED] v_lin *= 0.95; -> Removed artificial decay for smoother feel

            // [NEW] Output Smoothing (The Silky Filter)
            // Blends new velocity with old velocity to round off sharp edges.
            v_lin_smooth = 0.2 * v_target + 0.8 * v_lin_smooth;
            v_lin = v_lin_smooth;

            p_virt += v_lin * DT;

            // Rotation
            Eigen::Quaterniond q_diff = q_home * q_virt.inverse();
            Eigen::AngleAxisd aa(q_diff);
            double angle = aa.angle();
            if (angle > M_PI) angle -= 2*M_PI; else if (angle < -M_PI) angle += 2*M_PI;
            
            Eigen::Vector3d T_spring = cfg.K_rot * (aa.axis() * angle); 
            Eigen::Vector3d T_damp   = -cfg.B_rot * w_ang;
            Eigen::Vector3d acc_rot = (T_active + T_spring + T_damp) / cfg.M_rot;
            w_ang += acc_rot * DT;
            q_virt = integrateQuat(q_virt, w_ang, DT);

            // Workspace
            if ((p_virt - p_home).norm() > cfg.workspace_limit) {
                p_virt = p_home + (p_virt - p_home).normalized() * cfg.workspace_limit;
                v_lin.setZero();
                v_lin_smooth.setZero();
            }

            // D. DIFFERENTIAL SERVO-J
            Eigen::Vector3d v_cart = v_lin + cfg.correction_gain * (p_virt - p_real);
            
            Eigen::Quaterniond q_err_real = q_virt * q_real.inverse();
            Eigen::AngleAxisd aa_real(q_err_real);
            double ang_real = aa_real.angle();
            if (ang_real > M_PI) ang_real -= 2*M_PI; else if (ang_real < -M_PI) ang_real += 2*M_PI;
            Eigen::Vector3d w_cart = w_ang + cfg.correction_gain * (aa_real.axis() * ang_real);

            Eigen::VectorXd twist(6);
            twist << v_cart.x(), v_cart.y(), v_cart.z(), w_cart.x(), w_cart.y(), w_cart.z();

            Eigen::MatrixXd J = UR3Kinematics::getJacobian(actual_q_vec);
            Eigen::VectorXd qd_eigen = TaskJointMapping::mapTwistToJointVel(J, twist);

            q_target_eigen += qd_eigen * DT;

            std::vector<double> q_target_vec(6);
            for(int i=0; i<6; ++i) q_target_vec[i] = q_target_eigen(i);

            rtde_tx.servoJ(q_target_vec, 0.0, 0.0, DT, LOOKAHEAD_TIME, SERVO_GAIN);

            // Log
            static int c = 0;
            if (++c > 25) {
                std::cout << "\rErr: " << std::fixed << std::setprecision(1) << (p_real - p_home).norm()*1000 
                          << "mm | I-Force: " << (cfg.Ki_pos * error_sum).norm() 
                          << "N | " << (user_pushing ? "[PUSH]" : "[RET]") << "   " << std::flush;
                c = 0;
            }

            std::this_thread::sleep_until(t_start + std::chrono::milliseconds(8));
        }

        std::cout << "\n>>> SAFE STOP <<<\n";
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "ERROR: " << e.what() << std::endl;
        try { RTDEControlInterface tx(ip); tx.servoStop(); } catch(...) {}
    }
    return 0;
}



/*

cd ~/artc_robotics_ws/build
cmake ../src/ur3_admittance_control
make optimized_controller
./optimized_controller

*/