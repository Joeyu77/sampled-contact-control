/**
 * ================================================================================================
 * PROJECT: UR16e COMPLIANT TRAJECTORY TRACKING (MASSIVE 3D DIAGONAL SWEEP)
 * TARGET: src/pure_elastic_trajectory_tracking.cpp
 * AUTHOR: Yu Zhenhao (Artc Robotics)
 * * OVERVIEW:
 * - Pure Position-Based Impedance Control (PBIC).
 * - Phase 1: Moves to a HIGH Start Pose (Z = 0.60m).
 * - Phase 2: Performs a massive 6D compliant sweep (Y-axis displacement > 50cm, Z drops, X sweeps).
 * - Total travel distance approaches ~1 meter over 24 seconds.
 * - 125Hz CSV data logging included for X, Y, Z axes.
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

// struct Config {
//     double dt = 0.008; 
    
//     // SOFT Profile tuned for MASSIVE spatial 3D sweeps
//     double M_pos = 2.0;     
//     double B_pos = 80.0;    
//     double K_pos = 20.0;    

//     double M_rot = 1.0;      
//     double B_rot = 15.0;     
//     double K_rot = 3.0;     

//     double tool_mass = 0.0;  
//     double filter_alpha = 0.2; 
//     double deadzone = 2.5;   

//     double K_clik = 0.5;     

//     double max_lin_vel = 0.50;   
//     double max_rot_vel = 0.50;    
    
//     // Expanded workspace radius to safely accommodate a 1-meter diagonal sweep
//     double workspace_r = 0.95;   

//     double servo_lookahead = 0.1;
//     double servo_gain = 300.0;
// };

struct Config {
    double dt = 0.008; 
    
    // [MODIFIED] SENSITIVE IMPEDANCE PARAMETERS
    double M_pos = 1.5;     // Lower virtual mass
    double B_pos = 30.0;    // [REDUCED] Lower damping for fluid movement
    double K_pos = 8.0;     // [REDUCED] Very soft spring for high sensitivity

    double M_rot = 0.8;      
    double B_rot = 10.0;     
    double K_rot = 1.5;     

    double tool_mass = 0.0;  
    double filter_alpha = 0.2; 
    double deadzone = 2.5;   // [RESTORED] Original 2.5N threshold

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
        std::cout << "[CALIB] Measuring environmental bias for 1 second..." << std::endl;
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
        std::cout << "[CALIB] Bias Captured: " << force_offset.transpose() << " N\n" << std::endl;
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
        std::cout << ">>> MASSIVE 6D ELASTIC TRACKING (1-METER SWEEP) <<<\n";
        std::cout << "Starting automatic calibration in 2 seconds...\n";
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

        // =======================================================
        // PHASE 1: MOVE TO HIGH START POS (Z = 600mm)
        // =======================================================
        std::cout << "\n[PHASE 1] Moving safely to HIGH Start Position...\n";
        
        // START POS: Z is 1.5x higher (0.600m), Y is at -0.200m
        std::vector<double> start_pose = {-0.350, -0.200, 0.600, 0.120, -3.120, -0.130}; 
        
        double slow_speed = 0.05; 
        double slow_accel = 0.05; 
        rtde_tx.moveL(start_pose, slow_speed, slow_accel);
        std::cout << "[INFO] Arrived at High Start Position.\n";

        // =======================================================
        // PHASE 2: MASSIVE 6D COMPLIANT SWEEP 
        // =======================================================
        // TARGET POS: 
        // Y shifts to -0.750m (Delta Y = 55cm)
        // Z drops to 0.200m (Delta Z = -40cm)
        // X sweeps to 0.300m (Delta X = 65cm)
        std::vector<double> target_pose = {0.300, -0.750, 0.200, 1.680, -2.640, 0.020};

        Eigen::Vector3d p_start(start_pose[0], start_pose[1], start_pose[2]);
        Eigen::Vector3d p_target(target_pose[0], target_pose[1], target_pose[2]);

        // Convert rotation vectors to Quaternions for SLERP
        Eigen::Quaterniond q_start(rvToMatrix({start_pose[3], start_pose[4], start_pose[5]}));
        Eigen::Quaterniond q_target_ori(rvToMatrix({target_pose[3], target_pose[4], target_pose[5]}));
        
        // Extended to 24 seconds due to the extremely large travel distance (~0.95 meters total)
        double total_travel_time = 24.0; 
        double t_elapsed = 0.0;

        Eigen::Vector3d p_virt = p_start;
        Eigen::Quaterniond q_virt = q_start;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();
        
        Eigen::Vector3d f_filtered = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_filtered = Eigen::Vector3d::Zero();

        std::vector<double> q_curr_vec = rtde_rx.getActualQ();
        Eigen::VectorXd q_target_joint = Eigen::Map<Eigen::VectorXd>(q_curr_vec.data(), 6);

        std::cout << "\n[PHASE 2] Commencing 24-second massive 3D diagonal sweep...\n";
        std::cout << ">>> INTERACTION ALLOWED. ROBOT WILL SNAP BACK IF RELEASED <<<\n";

        while (g_running && t_elapsed < total_travel_time) {
            auto t0 = std::chrono::steady_clock::now();

            std::vector<double> ft_raw = rtde_rx.getActualTCPForce();
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            std::vector<double> q_actual = rtde_rx.getActualQ();
            
            Eigen::Vector3d p_actual(tcp_pose[0], tcp_pose[1], tcp_pose[2]);
            Eigen::Matrix3d R_actual = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
            Eigen::Quaterniond q_actual_quat(R_actual);

            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            Eigen::Vector3d G_tool = R_actual.transpose() * G_base;

            Eigen::Vector3d F_raw(ft_raw[0], ft_raw[1], ft_raw[2]);
            Eigen::Vector3d T_raw(ft_raw[3], ft_raw[4], ft_raw[5]);
            Eigen::Vector3d F_ext = F_raw - G_tool - bias_corrector.force_offset; 

            f_filtered = cfg.filter_alpha * F_ext + (1.0 - cfg.filter_alpha) * f_filtered;
            
            double f_norm = f_filtered.norm();
            if (f_norm < cfg.deadzone) f_filtered.setZero();
            else f_filtered = f_filtered * ((f_norm - cfg.deadzone) / f_norm);

            // =================================================================
            // TIME ADVANCES & 6D TARGET GENERATION (SLERP + LERP)
            // =================================================================
            t_elapsed += cfg.dt; 
            double s = std::min(1.0, t_elapsed / total_travel_time);
            double s_smooth = s * s * (3.0 - 2.0 * s); 
            
            // Linear Interpolation for 3D Position
            Eigen::Vector3d p_set = p_start + s_smooth * (p_target - p_start);
            // Spherical Linear Interpolation (SLERP) for smooth Rotation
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
            t_filtered = cfg.filter_alpha * (T_raw - bias_corrector.torque_offset) + (1.0 - cfg.filter_alpha) * t_filtered;
            
            double t_norm = t_filtered.norm();
            if (t_norm < 1.0) t_filtered.setZero();
            else t_filtered = t_filtered * ((t_norm - 1.0) / t_norm);

            Eigen::Vector3d acc_rot = (t_filtered - cfg.B_rot * w_ang - rot_spring_torque) / cfg.M_rot;
            w_ang += acc_rot * cfg.dt;

            if (v_lin.norm() > cfg.max_lin_vel) v_lin = v_lin.normalized() * cfg.max_lin_vel;
            if (w_ang.norm() > cfg.max_rot_vel) w_ang = w_ang.normalized() * cfg.max_rot_vel;

            p_virt += v_lin * cfg.dt;
            q_virt = integrateQuat(q_virt, w_ang, cfg.dt);

            if ((p_virt - p_set).norm() > cfg.workspace_r) {
                p_virt = p_set + (p_virt - p_set).normalized() * cfg.workspace_r;
                v_lin.setZero();
            }

            // CLIK SOLVER
            Eigen::Vector3d p_drift = p_virt - p_actual;
            Eigen::Quaterniond q_drift_quat = q_virt * q_actual_quat.inverse();
            Eigen::AngleAxisd aa_drift(q_drift_quat);
            double ang_drift = aa_drift.angle();
            if (ang_drift > M_PI) ang_drift -= 2*M_PI; 
            if (ang_drift < -M_PI) ang_drift += 2*M_PI;
            Eigen::Vector3d w_drift = aa_drift.axis() * ang_drift;

            Eigen::VectorXd twist(6);
            twist << v_lin.x() + cfg.K_clik * p_drift.x(), 
                     v_lin.y() + cfg.K_clik * p_drift.y(), 
                     v_lin.z() + cfg.K_clik * p_drift.z(), 
                     w_ang.x() + cfg.K_clik * w_drift.x(), 
                     w_ang.y() + cfg.K_clik * w_drift.y(), 
                     w_ang.z() + cfg.K_clik * w_drift.z();

            Eigen::MatrixXd J(6,6);
            kin_solver.getJacobian(q_actual, J);
            Eigen::VectorXd q_dot = solveDLS(J, twist);
            q_target_joint += q_dot * cfg.dt;

            std::vector<double> q_cmd_vec(6);
            for(int i=0; i<6; ++i) q_cmd_vec[i] = q_target_joint(i);
            rtde_tx.servoJ(q_cmd_vec, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

            // LOGGING 3D DATA
            if (log_file.is_open()) {
                log_file << std::fixed << std::setprecision(5) 
                         << t_elapsed << ","
                         << p_set.x() << "," << p_actual.x() << ","
                         << p_set.y() << "," << p_actual.y() << ","
                         << p_set.z() << "," << p_actual.z() << ","
                         << f_norm << "\n";
            }

            static int cnt = 0;
            if (++cnt > 12) {
                double progress = s * 100.0;
                std::cout << "\r[MOVING] 6D Tracking... Progress: " << std::fixed << std::setprecision(1) << progress 
                          << "% | Pos Err: " << std::setprecision(1) << ((p_actual - p_set).norm() * 1000) 
                          << " mm | Force: " << std::setprecision(1) << f_norm << " N    " << std::flush;
                cnt = 0;
            }

            std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
        }

        if (log_file.is_open()) log_file.close();
        std::cout << "\n[ARRIVED] Target 2 reached. Exiting safely." << std::endl;
        
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "CRITICAL ERROR: " << e.what() << std::endl;
    }
    return 0;
}

/*

cd ~/artc_robotics_ws/build
make -j4
./pure_elastic_trajectory_tracking

*/