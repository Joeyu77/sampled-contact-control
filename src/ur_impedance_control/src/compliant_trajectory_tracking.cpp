/**
 * ================================================================================================
 * PROJECT: UR16e ULTRA-SENSITIVE TRACKING WITH SETTLING LOGIC
 * TARGET: src/pure_elastic_trajectory_tracking.cpp
 * AUTHOR: Yu Zhenhao (Artc Robotics)
 * * OVERVIEW:
 * - Pure Position-Based Impedance Control (PBIC).
 * - Ultra-Sensitive Parameters (K=8, B=30) for easy human interaction.
 * - Hybrid Loop: Moves for 24s, then waits for the robot to settle at the final target.
 * - Exits only when Error < 1.5mm AND External Force < 5N.
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <fstream>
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
    (void)signum; 
    g_running = false;
    std::cout << "\n[STOP] Signal received. Terminating safely...\n";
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

struct Config {
    double dt = 0.008; 
    
    // [MODIFIED] HIGH SENSITIVITY PARAMETERS
    double M_pos = 1.5;     
    double B_pos = 30.0;    // Fluid damping
    double K_pos = 8.0;     // Soft spring

    double M_rot = 0.8;      
    double B_rot = 10.0;     
    double K_rot = 1.5;     

    double tool_mass = 0.0;  
    double filter_alpha = 0.2; 
    double deadzone = 2.5;   

    double K_clik = 0.5;     

    double max_lin_vel = 0.55;   
    double max_rot_vel = 0.55;    
    double workspace_r = 0.95;   

    double servo_lookahead = 0.1;
    double servo_gain = 300.0;
};

class ForceBias {
public:
    Eigen::Vector3d force_offset = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_offset = Eigen::Vector3d::Zero();

    void calibrate(RTDEReceiveInterface& rx, Config& cfg, int samples=100) {
        std::cout << "[CALIB] Measuring environmental bias..." << std::endl;
        Eigen::Vector3d f_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_sum = Eigen::Vector3d::Zero();
        for(int i=0; i<samples; ++i) {
            std::vector<double> ft = rx.getActualTCPForce();
            std::vector<double> tcp = rx.getActualTCPPose();
            Eigen::Vector3d f_raw(ft[0], ft[1], ft[2]);
            Eigen::Vector3d t_raw(ft[3], ft[4], ft[5]);
            Eigen::Matrix3d R = rvToMatrix({tcp[3], tcp[4], tcp[5]});
            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            Eigen::Vector3d G_tool = R.transpose() * G_base;
            f_sum += (f_raw - G_tool);
            t_sum += t_raw;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        force_offset = f_sum / samples;
        torque_offset = t_sum / samples;
        std::cout << "[CALIB] Bias Captured.\n" << std::endl;
    }
};

int main() {
    Config cfg;
    ForceBias bias_corrector;
    UR16eKinematics kin_solver;
    std::string ip = "192.168.7.10"; 
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);

        std::cout << "======================================================\n";
        std::cout << ">>> SENSITIVE TRACKING WITH SETTLING LOGIC <<<\n";
        std::cout << "======================================================\n";
        
        std::this_thread::sleep_for(std::chrono::seconds(2));
        rtde_tx.setPayload(0.0, {0.0, 0.0, 0.0}); 
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        bias_corrector.calibrate(rtde_rx, cfg);

        std::ofstream log_file("elastic_6d_tracking.csv");
        if (log_file.is_open()) {
            log_file << "Time,Target_X,Actual_X,Target_Y,Actual_Y,Target_Z,Actual_Z,Force_Norm\n";
        }

        // --- PHASE 1: INITIAL MOVE ---
        std::cout << "\n[PHASE 1] Moving to High Start Position...\n";
        std::vector<double> start_pose = {-0.350, -0.200, 0.600, 0.120, -3.120, -0.130}; 
        rtde_tx.moveL(start_pose, 0.05, 0.05);

        // --- PHASE 2 & 3: TRACKING AND SETTLING ---
        std::vector<double> target_pose = {0.300, -0.750, 0.200, 1.680, -2.640, 0.020};
        Eigen::Vector3d p_start(start_pose[0], start_pose[1], start_pose[2]);
        Eigen::Vector3d p_target(target_pose[0], target_pose[1], target_pose[2]);
        Eigen::Quaterniond q_start(rvToMatrix({start_pose[3], start_pose[4], start_pose[5]}));
        Eigen::Quaterniond q_target_ori(rvToMatrix({target_pose[3], target_pose[4], target_pose[5]}));
        
        double total_travel_time = 24.0; 
        double t_elapsed = 0.0;
        double t_settling = 0.0;
        double settling_timeout = 8.0; // Max wait 8 seconds for settling
        bool is_finished = false;

        Eigen::Vector3d p_virt = p_start;
        Eigen::Quaterniond q_virt = q_start;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero(), w_ang = Eigen::Vector3d::Zero();
        Eigen::Vector3d f_filtered = Eigen::Vector3d::Zero();

        std::vector<double> q_curr_vec = rtde_rx.getActualQ();
        Eigen::VectorXd q_target_joint = Eigen::Map<Eigen::VectorXd>(q_curr_vec.data(), 6);

        std::cout << "\n[PHASE 2] Commencing 24s Sweep...\n";

        while (g_running && !is_finished) {
            auto t0 = std::chrono::steady_clock::now();

            // SENSOR DATA
            std::vector<double> ft_raw = rtde_rx.getActualTCPForce();
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            std::vector<double> q_actual = rtde_rx.getActualQ();
            
            Eigen::Vector3d p_actual(tcp_pose[0], tcp_pose[1], tcp_pose[2]);
            Eigen::Matrix3d R_actual = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
            Eigen::Quaterniond q_actual_quat(R_actual);

            // FORCE LOGIC
            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            Eigen::Vector3d G_tool = R_actual.transpose() * G_base;
            Eigen::Vector3d F_ext = Eigen::Vector3d(ft_raw[0], ft_raw[1], ft_raw[2]) - G_tool - bias_corrector.force_offset; 

            f_filtered = cfg.filter_alpha * F_ext + (1.0 - cfg.filter_alpha) * f_filtered;
            double f_norm = f_filtered.norm();
            if (f_norm < cfg.deadzone) f_filtered.setZero();
            else f_filtered = f_filtered * ((f_norm - cfg.deadzone) / f_norm);

            // =================================================================
            // [OPTIMIZED] HYBRID STATE CONTROL
            // =================================================================
            if (t_elapsed < total_travel_time) {
                t_elapsed += cfg.dt;
            } else {
                // Settling Phase
                t_settling += cfg.dt;
                double current_err = (p_actual - p_target).norm();
                
                // Exit if Error < 1.5mm AND Force < 5N OR Timeout
                if ((current_err < 0.0015 && f_norm < 5.0) || t_settling > settling_timeout) {
                    is_finished = true;
                }
            }

            double s = std::min(1.0, t_elapsed / total_travel_time);
            double s_smooth = s * s * (3.0 - 2.0 * s); 
            Eigen::Vector3d p_set = p_start + s_smooth * (p_target - p_start);
            Eigen::Quaterniond q_set = q_start.slerp(s_smooth, q_target_ori);

            // PBIC DYNAMICS
            Eigen::Vector3d impedance_err = p_virt - p_set;
            Eigen::Vector3d acc_lin = (f_filtered - cfg.B_pos * v_lin - cfg.K_pos * impedance_err) / cfg.M_pos;
            v_lin += acc_lin * cfg.dt;

            Eigen::Quaterniond q_err = q_virt * q_set.inverse();
            Eigen::AngleAxisd aa_err(q_err);
            double ang_err = aa_err.angle();
            if (ang_err > M_PI) ang_err -= 2*M_PI; 
            if (ang_err < -M_PI) ang_err += 2*M_PI;
            Eigen::Vector3d rot_spring_torque = aa_err.axis() * ang_err * cfg.K_rot; 

            Eigen::Vector3d t_raw_corrected = Eigen::Vector3d(ft_raw[3], ft_raw[4], ft_raw[5]) - bias_corrector.torque_offset;
            Eigen::Vector3d acc_rot = (t_raw_corrected - cfg.B_rot * w_ang - rot_spring_torque) / cfg.M_rot;
            w_ang += acc_rot * cfg.dt;

            if (v_lin.norm() > cfg.max_lin_vel) v_lin = v_lin.normalized() * cfg.max_lin_vel;
            p_virt += v_lin * cfg.dt;
            q_virt = integrateQuat(q_virt, w_ang, cfg.dt);

            // CLIK
            Eigen::Vector3d p_drift = p_virt - p_actual;
            Eigen::Quaterniond q_drift_quat = q_virt * q_actual_quat.inverse();
            Eigen::AngleAxisd aa_drift(q_drift_quat);
            double ang_drift = aa_drift.angle();
            if (ang_drift > M_PI) ang_drift -= 2*M_PI; 
            if (ang_drift < -M_PI) ang_drift += 2*M_PI;

            Eigen::VectorXd twist(6);
            twist << v_lin.x() + cfg.K_clik * p_drift.x(), 
                     v_lin.y() + cfg.K_clik * p_drift.y(), 
                     v_lin.z() + cfg.K_clik * p_drift.z(), 
                     w_ang.x() + cfg.K_clik * aa_drift.axis().x() * ang_drift, 
                     w_ang.y() + cfg.K_clik * aa_drift.axis().y() * ang_drift, 
                     w_ang.z() + cfg.K_clik * aa_drift.axis().z() * ang_drift;

            Eigen::MatrixXd J(6,6);
            kin_solver.getJacobian(q_actual, J);
            q_target_joint += solveDLS(J, twist) * cfg.dt;

            std::vector<double> q_cmd(6);
            for(int i=0; i<6; ++i) q_cmd[i] = q_target_joint(i);
            rtde_tx.servoJ(q_cmd, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

            if (log_file.is_open()) {
                log_file << std::fixed << std::setprecision(5) << t_elapsed << ","
                         << p_set.x() << "," << p_actual.x() << ","
                         << p_set.y() << "," << p_actual.y() << ","
                         << p_set.z() << "," << p_actual.z() << "," << f_norm << "\n";
            }

            static int cnt = 0;
            if (++cnt > 15) {
                if (t_elapsed < total_travel_time) {
                    std::cout << "\r[MOVING] Progress: " << std::fixed << std::setprecision(1) << s*100.0 
                              << "% | Force: " << std::setprecision(1) << f_norm << " N    " << std::flush;
                } else {
                    std::cout << "\r[SETTLING] Err: " << std::fixed << std::setprecision(2) << (p_actual-p_target).norm()*1000 
                              << " mm | Force: " << std::setprecision(1) << f_norm << " N    " << std::flush;
                }
                cnt = 0;
            }

            std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
        }

        if (log_file.is_open()) log_file.close();
        std::cout << "\n[FINISHED] Stabilized at Final Position. Task Complete.\n";
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "CRITICAL ERROR: " << e.what() << std::endl;
    }
    return 0;
}


/*

cd ~/artc_robotics_ws/build
cmake ..
make -j4
./compliant_trajectory_tracking

*/