/**
 * ================================================================================================
 * PROJECT: UR16e SENSITIVE PBIC (CORRECTED WORKFLOW)
 * TARGET: src/compliant_trajectory_tracking.cpp
 * AUTHOR: Yu Zhenhao (Artc Robotics)
 * * FEATURES:
 * - Workflow Fix: FT Sensor is zeroed ONLY AFTER reaching the Start Position.
 * - Trajectory Stalling: Pauses when human pushes > 2.0N.
 * - Softer Impedance: K=20, B=35 for relaxed yielding.
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <csignal>
#include <atomic>

#include "ur16e_kinematics.hpp" 

using namespace ur_rtde;

std::atomic<bool> g_running(true);
void signal_handler(int signum) {
    (void)signum; 
    g_running = false;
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
    double lambda = (JJt.determinant() < 0.01) ? 0.1 : 0.01; 
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(6,6);
    return J_t * (JJt + lambda*lambda*I).inverse() * twist;
}

struct Config {
    double dt = 0.008; 
    double M_pos = 1.5; 
    
    // [YIELDING PARAMETERS]
    double B_pos = 35.0; 
    double K_pos = 20.0; 
    
    double M_rot = 0.8; 
    double B_rot = 12.0; 
    double K_rot = 1.0;
    
    double tool_mass = 0.0; 
    double filter_alpha = 0.2; 
    double deadzone = 2.5;
    
    double K_clik = 0.6; 
    double max_lin_vel = 0.8; 
    double max_rot_vel = 0.8;
    
    double servo_lookahead = 0.1; 
    double servo_gain = 300.0;
};

int main() {
    Config cfg;
    UR16eKinematics kin_solver;
    std::string ip = "192.168.7.10"; 
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);

        // =======================================================
        // PHASE 1: MOVE TO START POSITION FIRST
        // =======================================================
        std::vector<double> start_q_deg = {-117.88, -102.83, -81.13, -176.84, -92.72, 147.87};
        std::vector<double> target_p = {0.300, -0.500, 0.400, 0.938, -1.642, 1.924};

        std::vector<double> start_q_rad;
        for(int i=0; i<6; ++i) {
            start_q_rad.push_back(start_q_deg[i] * M_PI / 180.0);
        }

        std::cout << "[PHASE 1] Moving to Start Position...\n";
        rtde_tx.moveJ(start_q_rad, 1.0, 0.8);
        
        // Wait briefly for the robot to completely stabilize mechanically
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        // =======================================================
        // INITIALIZATION: SENSOR ZEROING AT START POSE
        // =======================================================
        std::cout << "[INIT] Arrived at start. Zeroing FT sensor to eliminate gravity/cable bias...\n";
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Crucial wait for sensor flush

        // Fetch actual cartesian start position dynamically
        std::vector<double> tcp_start = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_start(tcp_start[0], tcp_start[1], tcp_start[2]);
        Eigen::Quaterniond q_start(rvToMatrix({tcp_start[3], tcp_start[4], tcp_start[5]}));
        
        Eigen::Vector3d p_target(target_p[0], target_p[1], target_p[2]);
        Eigen::Quaterniond q_target(rvToMatrix({target_p[3], target_p[4], target_p[5]}));

        // =======================================================
        // PHASE 2: IMPEDANCE TRACKING
        // =======================================================
        double total_time = 16.0, t = 0.0;
        Eigen::Vector3d p_virt = p_start, v_lin = Eigen::Vector3d::Zero();
        Eigen::Quaterniond q_virt = q_start;
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();
        
        std::vector<double> q_now = rtde_rx.getActualQ();
        Eigen::VectorXd q_cmd = Eigen::Map<Eigen::VectorXd>(q_now.data(), 6);

        std::cout << "[PHASE 2] Starting Impedance Tracking (With Trajectory Stalling)...\n";
        std::cout << ">>> Everything is ready. You can now interact with the robot! <<<\n";

        while (g_running && (t < total_time || (p_virt - p_target).norm() > 0.003)) {
            auto t0 = std::chrono::steady_clock::now();
            
            std::vector<double> ft = rtde_rx.getActualTCPForce();
            std::vector<double> tcp = rtde_rx.getActualTCPPose();
            std::vector<double> q_act = rtde_rx.getActualQ();
            
            Eigen::Vector3d p_act(tcp[0], tcp[1], tcp[2]);
            Eigen::Matrix3d R_act = rvToMatrix({tcp[3], tcp[4], tcp[5]});
            Eigen::Quaterniond q_act_quat(R_act);

            Eigen::Vector3d F_ext(ft[0], ft[1], ft[2]);
            double f_norm = F_ext.norm();
            
            Eigen::Vector3d f_active = Eigen::Vector3d::Zero();
            if (f_norm >= cfg.deadzone) {
                f_active = F_ext * ((f_norm - cfg.deadzone) / f_norm);
            }

            // Trajectory Stalling Logic
            bool is_stalled = false;
            if (t < total_time) {
                if (f_active.norm() < 2.0) {
                    t += cfg.dt; 
                } else {
                    is_stalled = true; 
                }
            }

            double s = std::min(1.0, t / total_time);
            double s_smooth = s * s * (3.0 - 2.0 * s);

            Eigen::Vector3d p_ref = p_start + s_smooth * (p_target - p_start);
            Eigen::Quaterniond q_ref = q_start.slerp(s_smooth, q_target);

            // PBIC Dynamics
            v_lin += (f_active - cfg.B_pos * v_lin - cfg.K_pos * (p_virt - p_ref)) / cfg.M_pos * cfg.dt;
            p_virt += v_lin * cfg.dt;
            
            Eigen::AngleAxisd aa_err(q_virt * q_ref.inverse());
            w_ang += (-cfg.B_rot * w_ang - aa_err.axis() * aa_err.angle() * cfg.K_rot) / cfg.M_rot * cfg.dt;
            q_virt = integrateQuat(q_virt, w_ang, cfg.dt);

            // CLIK
            Eigen::AngleAxisd aa_drift(q_virt * q_act_quat.inverse());
            Eigen::VectorXd twist(6);
            twist << v_lin + cfg.K_clik * (p_virt - p_act), w_ang + cfg.K_clik * aa_drift.axis() * aa_drift.angle();

            Eigen::MatrixXd J(6,6);
            kin_solver.getJacobian(q_act, J);
            q_cmd += solveDLS(J, twist) * cfg.dt;

            std::vector<double> q_out(6);
            for(int i=0; i<6; ++i) q_out[i] = q_cmd(i);
            rtde_tx.servoJ(q_out, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

            static int cnt = 0;
            if (++cnt > 20) {
                if (t < total_time) {
                    if (is_stalled) {
                        std::cout << "\r[PAUSED] Yielding to human force...        " << std::flush;
                    } else {
                        std::cout << "\r[RUNNING] Progress: " << std::fixed << std::setprecision(1) << s*100.0 << "%    " << std::flush;
                    }
                } else {
                    std::cout << "\r[SETTLING] Waiting for physical convergence...  " << std::flush;
                }
                cnt = 0;
            }

            std::this_thread::sleep_until(t0 + std::chrono::milliseconds(8));
        }

        rtde_tx.servoStop();
        rtde_tx.stopScript();
        std::cout << "\n[DONE] Trajectory Completed.\n";

    } catch (std::exception& e) { std::cerr << "ERROR: " << e.what() << std::endl; }
    return 0;
}

/*

cd ~/artc_robotics_ws/build
make -j4
./pure_elastic_trajectory_tracking

*/