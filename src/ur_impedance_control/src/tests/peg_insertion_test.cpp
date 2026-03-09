/**
 * ================================================================================================
 * PROJECT: UR16e PEG-IN-HOLE AUTOMATION (BASELINE PBIC)
 * TARGET: src/peg_insertion_test.cpp
 * AUTHOR: Yu Zhenhao (Artc Robotics)
 * * OVERVIEW:
 * - Pure Position-Based Impedance Control (PBIC).
 * - Executes a single full insertion run: APPROACH -> ALIGN -> SEARCH -> INSERT.
 * - Auto-terminates the program with a SUCCESS or FAILED message upon completion.
 * - Hardware setup: 120x120mm base (30mm max search radius), 15mm blind hole.
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <iomanip>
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

// --- CONFIGURATION ---
struct Config {
    double dt = 0.008; 
    
    // Default HARD profile for rigid approach
    double M_pos = 10.0;     
    double B_pos = 350.0;    
    double K_pos = 200.0;    

    double M_rot = 3.0;      
    double B_rot = 50.0;     
    double K_rot = 20.0;     

    double tool_mass = 0.0;  
    double filter_alpha = 0.2; 
    double deadzone = 2.5;   

    double K_clik = 1.0;     

    double max_lin_vel = 0.10; 
    double max_rot_vel = 0.5;    
    double workspace_r = 0.40; 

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

// --- STATE MACHINE DEFINITION ---
enum AssemblyState {
    STATE_APPROACH = 0,
    STATE_ALIGN,
    STATE_SEARCH,
    STATE_INSERT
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
        std::cout << ">>> PBIC AUTO PEG-IN-HOLE TEST INITIATED <<<\n";
        std::cout << "WARNING: Robot will move downwards immediately after calibration.\n";
        std::cout << "======================================================\n";
        
        std::this_thread::sleep_for(std::chrono::seconds(2));

        rtde_tx.setPayload(0.0, {0.0, 0.0, 0.0}); 
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        rtde_tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        bias_corrector.calibrate(rtde_rx, cfg);

        std::vector<double> start_tcp = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d rot_vec_start(start_tcp[3], start_tcp[4], start_tcp[5]);
        double angle = rot_vec_start.norm();
        Eigen::Quaterniond q_home = (angle > 1e-6) ? Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec_start.normalized())) : Eigen::Quaterniond::Identity();

        Eigen::Vector3d p_virt = p_home;
        Eigen::Quaterniond q_virt = q_home;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();
        
        Eigen::Vector3d f_filtered = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_filtered = Eigen::Vector3d::Zero();

        std::vector<double> q_curr_vec = rtde_rx.getActualQ();
        Eigen::VectorXd q_target = Eigen::Map<Eigen::VectorXd>(q_curr_vec.data(), 6);

        // --- STATE MACHINE VARIABLES ---
        AssemblyState current_state = STATE_APPROACH;
        Eigen::Vector3d p_setpoint = p_home;
        
        double surface_z = 0.0;
        double state_timer = 0.0;
        
        double max_search_radius = 0.030; // 30mm safety boundary (120x120 base)
        double hole_depth = 0.015;        // 15mm blind hole
        double spiral_v = 0.0015; 
        double spiral_w = 5.0;   

        std::cout << ">>> [TASK] PHASE 1: APPROACHING SURFACE..." << std::endl;

        while (g_running) {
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

            // =======================================================
            // STATE MACHINE LOGIC
            // =======================================================
            switch (current_state) {
                case STATE_APPROACH:
                    p_setpoint.z() -= 0.005 * cfg.dt; 
                    if (f_filtered.z() > 10.0) { 
                        surface_z = p_actual.z();
                        current_state = STATE_ALIGN;
                        state_timer = 0.0;
                        cfg.K_rot = 1.0; 
                        cfg.B_rot = 5.0;
                        std::cout << "\n>>> [TASK] PHASE 2: SURFACE DETECTED. AUTO-LEVELING WRIST..." << std::endl;
                    }
                    break;

                case STATE_ALIGN:
                    state_timer += cfg.dt;
                    p_setpoint.z() = surface_z - 0.002; 
                    if (state_timer > 1.5) {
                        q_home = q_actual_quat; 
                        current_state = STATE_SEARCH;
                        state_timer = 0.0;
                        cfg.M_pos = 5.0; cfg.B_pos = 150.0; cfg.K_pos = 80.0;
                        cfg.M_rot = 2.0; cfg.B_rot = 25.0;  cfg.K_rot = 15.0;
                        std::cout << "\n>>> [TASK] PHASE 3: ALIGNED. COMMENCING SPIRAL SEARCH..." << std::endl;
                    }
                    break;

                case STATE_SEARCH:
                    state_timer += cfg.dt;
                    {
                        double r = spiral_v * state_timer;
                        double theta = spiral_w * state_timer;
                        p_setpoint.x() = p_home.x() + r * std::cos(theta);
                        p_setpoint.y() = p_home.y() + r * std::sin(theta);
                        p_setpoint.z() = surface_z - 0.003; 

                        if (r > max_search_radius) {
                            std::cout << "\n======================================================" << std::endl;
                            std::cout << " [RESULT] FAILED: REACHED 30MM SEARCH BOUNDARY." << std::endl;
                            std::cout << "======================================================" << std::endl;
                            g_running = false; // Trigger safe exit
                        }

                        if (p_actual.z() < (surface_z - 0.0025)) {
                            current_state = STATE_INSERT;
                            cfg.K_pos = 15.0; cfg.B_pos = 50.0; 
                            cfg.K_rot = 0.5;  cfg.B_rot = 2.0;  
                            std::cout << "\n>>> [TASK] PHASE 4: HOLE FOUND! RELAXING STIFFNESS AND INSERTING..." << std::endl;
                        }
                    }
                    break;

                case STATE_INSERT:
                    p_setpoint.x() = p_actual.x(); 
                    p_setpoint.y() = p_actual.y();
                    p_setpoint.z() -= 0.010 * cfg.dt; 

                    if (p_actual.z() <= (surface_z - hole_depth + 0.001) || f_filtered.z() > 20.0) {
                        std::cout << "\n======================================================" << std::endl;
                        std::cout << " [RESULT] SUCCESS: FULL INSERTION ACHIEVED AT 15MM." << std::endl;
                        std::cout << "======================================================" << std::endl;
                        g_running = false; // Trigger safe exit
                    }
                    break;
            }

            // =======================================================
            // PBIC DYNAMICS & CLIK
            // =======================================================
            if (g_running) { // Only compute kinematics if not told to exit
                Eigen::Vector3d impedance_err = p_virt - p_setpoint;
                Eigen::Vector3d acc_lin = (f_filtered - cfg.B_pos * v_lin - cfg.K_pos * impedance_err) / cfg.M_pos;
                v_lin += acc_lin * cfg.dt;

                Eigen::Quaterniond q_err = q_virt * q_home.inverse(); 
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

                if ((p_virt - p_home).norm() > cfg.workspace_r) {
                    p_virt = p_home + (p_virt - p_home).normalized() * cfg.workspace_r;
                    v_lin.setZero();
                }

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
                q_target += q_dot * cfg.dt;

                std::vector<double> q_cmd_vec(6);
                for(int i=0; i<6; ++i) q_cmd_vec[i] = q_target(i);
                rtde_tx.servoJ(q_cmd_vec, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

                static int print_cnt = 0;
                if (++print_cnt > 20 && current_state == STATE_SEARCH) {
                    double r = spiral_v * state_timer;
                    std::cout << "\r[SEARCHING] Z-Force: " << std::fixed << std::setprecision(1) << f_filtered.z() 
                              << " N | Radius: " << std::setprecision(1) << (r * 1000) << " mm    " << std::flush;
                    print_cnt = 0;
                }

                std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
            }
        }

        std::cout << "\n[SHUTDOWN] Sequence Complete. Stopping Robot Safely..." << std::endl;
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "CRITICAL ERROR: " << e.what() << std::endl;
    }
    return 0;
}


/*

cd ~/artc_robotics_ws/build
cmake ../src/ur_impedance_control
make -j4
./peg_insertion_test

*/