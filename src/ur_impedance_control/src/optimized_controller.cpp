/**
 * ================================================================================================
 * PROJECT: UR16e 6D ADMITTANCE (Z-AXIS DROOP FIX)
 * AUTHOR: Artc Robotics
 * * DIAGNOSIS:
 * - Robot sags -40mm in Z. This means Gravity Comp is too weak.
 * - Missing Force = K_pos * Error = 100 * 0.04 = 4.0 N.
 * * FIX APPLIED:
 * 1. INCREASED tool_mass (0.6 -> 1.0): Physically accounts for the missing 4N.
 * 2. UNLEASHED Integral (Limit 6N -> 15N): Allows I-term to generate enough lift.
 * 3. TUNED Damping (B=400): Keeps it stable despite higher mass.
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <csignal>
#include <atomic>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "ur16e_kinematics.hpp" 

using namespace ur_rtde;

std::atomic<bool> g_running(true);
void signal_handler(int signum) {
    g_running = false;
    std::cout << "\n[STOP] Signal received.\n";
}

// --- MATH HELPERS ---
Eigen::Matrix3d rvToMatrix(const std::vector<double>& rv) {
    double angle = std::sqrt(rv[0]*rv[0] + rv[1]*rv[1] + rv[2]*rv[2]);
    if (angle < 1e-6) return Eigen::Matrix3d::Identity();
    Eigen::Vector3d axis(rv[0]/angle, rv[1]/angle, rv[2]/angle);
    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

Eigen::Quaterniond integrateQuat(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_q(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_q * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

Eigen::VectorXd solveDLS(const Eigen::MatrixXd& J, const Eigen::VectorXd& twist) {
    Eigen::MatrixXd J_t = J.transpose();
    Eigen::MatrixXd JJt = J * J_t;
    double manipulability = std::sqrt(JJt.determinant());
    double lambda = (manipulability < 0.01) ? 0.1 : 0.01; 
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(6,6);
    return J_t * (JJt + lambda*lambda*I).inverse() * twist;
}

// =================================================================================
// CONTROLLER CONFIGURATION (AGGRESSIVE Z-FIX)
// =================================================================================
struct Config {
    double dt = 0.008; 

    // --- PHYSICS ---
    double M_pos = 10.0;     
    double B_pos = 400.0;    // High damping for stability
    double K_pos = 100.0;    
    
    // [FIX 1] Stronger Integral Gain
    // Increased from 5.0 to 15.0 to aggressively pull Z back to 0
    double Ki_pos = 15.0;    

    double M_rot = 3.0;      
    double B_rot = 50.0;     
    double K_rot = 20.0;     

    // --- HARDWARE & GRAVITY ---
    // [FIX 2] INCREASED MASS (Critical)
    // 0.6kg was too light, causing the -40mm sag.
    // 1.0kg will provide ~4N extra upward lift naturally.
    double tool_mass = 1.0; 
    
    double deadzone = 2.5;    
    double filter_alpha = 0.08; 

    // --- LIMITS ---
    double max_lin_vel = 0.25;
    double max_rot_vel = 0.5;
    double workspace_r = 0.30;
    
    // [FIX 3] INTEGRAL CLAMP UNLEASHED
    // Increased from 6.0N to 15.0N.
    // This allows the integrator to hold up to 1.5kg of uncompensated weight.
    double max_integral_force = 15.0; 

    double servo_lookahead = 0.1;
    double servo_gain = 300.0;
};

int main() {
    Config cfg;
    std::string ip = "192.168.7.10"; 
    std::signal(SIGINT, signal_handler);
    UR16eKinematics kin_solver;

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);

        std::cout << ">>> UR16e Z-AXIS FIX CONTROLLER <<<" << std::endl;
        std::cout << "[CONFIG] Mass=1.0kg | Ki=15.0 | I-Limit=15N" << std::endl;

        // FORCE RESET
        std::cout << "[INIT] Forcing Payload to 0.0kg..." << std::endl;
        rtde_tx.setPayload(0.0, {0.0, 0.0, 0.0}); 
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // ZERO SENSOR
        std::cout << "[INIT] Zeroing Sensor (DO NOT TOUCH)..." << std::endl;
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // INITIALIZE STATE
        std::vector<double> start_tcp = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        
        Eigen::Vector3d rot_vec_start(start_tcp[3], start_tcp[4], start_tcp[5]);
        double angle = rot_vec_start.norm();
        Eigen::Quaterniond q_home = (angle > 1e-6) ? 
            Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec_start.normalized())) : 
            Eigen::Quaterniond::Identity();

        Eigen::Vector3d p_virt = p_home;
        Eigen::Quaterniond q_virt = q_home;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();
        
        Eigen::Vector3d p_error_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d f_filtered = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_filtered = Eigen::Vector3d::Zero();

        std::vector<double> q_curr_vec = rtde_rx.getActualQ();
        Eigen::VectorXd q_target = Eigen::Map<Eigen::VectorXd>(q_curr_vec.data(), 6);

        std::cout << ">>> READY. MONITOR Z-ERROR BELOW. <<<" << std::endl;

        while (g_running) {
            auto t0 = std::chrono::steady_clock::now();

            // 1. SENSE
            std::vector<double> ft_raw = rtde_rx.getActualTCPForce();
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            std::vector<double> q_actual = rtde_rx.getActualQ();
            
            // 2. GRAVITY COMP
            Eigen::Matrix3d R_curr = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            Eigen::Vector3d G_tool = R_curr.transpose() * G_base;

            Eigen::Vector3d F_raw(ft_raw[0], ft_raw[1], ft_raw[2]);
            Eigen::Vector3d T_raw(ft_raw[3], ft_raw[4], ft_raw[5]);

            Eigen::Vector3d F_net = F_raw - G_tool; 
            Eigen::Vector3d T_net = T_raw; 

            // 3. FILTER
            f_filtered = cfg.filter_alpha * F_net + (1.0 - cfg.filter_alpha) * f_filtered;
            t_filtered = cfg.filter_alpha * T_net + (1.0 - cfg.filter_alpha) * t_filtered;

            bool user_is_pushing = (f_filtered.norm() > cfg.deadzone);
            if (!user_is_pushing) f_filtered.setZero();
            if (t_filtered.norm() < 1.0) t_filtered.setZero();

            // 4. PHYSICS ENGINE
            Eigen::Vector3d p_err = p_virt - p_home;

            // INTEGRATOR LOGIC
            // We ALWAYS integrate to fix the droop, unless pushing very hard
            if (f_filtered.norm() < 15.0) { 
                p_error_sum += p_err * cfg.dt;
            }

            // ANTI-WINDUP
            double current_integral_force = (p_error_sum * cfg.Ki_pos).norm();
            if (current_integral_force > cfg.max_integral_force) {
                p_error_sum = p_error_sum * (cfg.max_integral_force / current_integral_force);
            }
            
            // DYNAMICS
            Eigen::Vector3d acc_lin = (f_filtered 
                                     - cfg.B_pos * v_lin 
                                     - cfg.K_pos * p_err 
                                     - cfg.Ki_pos * p_error_sum) / cfg.M_pos;
            
            v_lin += acc_lin * cfg.dt;

            // Rotation
            Eigen::Quaterniond q_err = q_virt * q_home.inverse();
            Eigen::AngleAxisd aa_err(q_err);
            double ang_err = aa_err.angle();
            if (ang_err > M_PI) ang_err -= 2*M_PI; 
            if (ang_err < -M_PI) ang_err += 2*M_PI;
            
            Eigen::Vector3d rot_spring_torque = aa_err.axis() * ang_err * cfg.K_rot; 
            Eigen::Vector3d acc_rot = (t_filtered - cfg.B_rot * w_ang - rot_spring_torque) / cfg.M_rot;
            w_ang += acc_rot * cfg.dt;

            // 5. SAFETY
            if (v_lin.norm() > cfg.max_lin_vel) v_lin = v_lin.normalized() * cfg.max_lin_vel;
            if (w_ang.norm() > cfg.max_rot_vel) w_ang = w_ang.normalized() * cfg.max_rot_vel;

            p_virt += v_lin * cfg.dt;
            q_virt = integrateQuat(q_virt, w_ang, cfg.dt);

            if ((p_virt - p_home).norm() > cfg.workspace_r) {
                p_virt = p_home + (p_virt - p_home).normalized() * cfg.workspace_r;
                v_lin.setZero();
            }

            // 6. IK
            Eigen::VectorXd twist(6);
            twist << v_lin.x(), v_lin.y(), v_lin.z(), w_ang.x(), w_ang.y(), w_ang.z();

            Eigen::MatrixXd J(6,6);
            kin_solver.getJacobian(q_actual, J);

            Eigen::VectorXd q_dot = solveDLS(J, twist);
            q_target += q_dot * cfg.dt;

            // 7. ACTUATE
            std::vector<double> q_cmd_vec(6);
            for(int i=0; i<6; ++i) q_cmd_vec[i] = q_target(i);

            rtde_tx.servoJ(q_cmd_vec, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

            // 8. LOGGING
            static int cnt = 0;
            if (++cnt > 12) {
                // Monitor the Integral Term -> This acts as the "Auto-Leveling" force
                std::cout << "\rZ-Err: " << std::fixed << std::setprecision(1) << (p_err.z() * 1000) 
                          << "mm | Auto-Lift: " << (p_error_sum.z() * cfg.Ki_pos) << "N " << std::flush;
                cnt = 0;
            }

            std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
        }

        std::cout << "\nStopping..." << std::endl;
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "ERROR: " << e.what() << std::endl;
        try { RTDEControlInterface tx(ip); tx.servoStop(); } catch(...) {}
    }
    return 0;
}