/**
 * ================================================================================================
 * PROJECT: UR16e AUTOMATED IMPEDANCE CONTROL VALIDATION (CLIK OPTIMIZED)
 * TARGET: src/impedance_auto_test.cpp
 * AUTHOR: Yu Zhenhao (Artc Robotics)
 * * OVERVIEW:
 * - Pure Position-Based Impedance Control (PBIC).
 * - Implemented Closed-Loop Inverse Kinematics (CLIK) to completely eradicate Jacobian 
 * numerical integration drift. Ensures the physical TCP tracks the virtual mass with sub-mm accuracy.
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
    
    // === Impedance Dynamics ===
    double M_pos = 10.0;     
    double B_pos = 350.0;    
    double K_pos = 200.0;    
    double Ki_pos = 0.0;     

    double M_rot = 3.0;      
    double B_rot = 50.0;     
    double K_rot = 20.0;     

    double tool_mass = 0.0;  
    double filter_alpha = 0.2; 
    double deadzone = 2.5;   

    // [NEW] CLIK Gain to fix integration drift
    double K_clik = 1.5;    

    double max_lin_vel = 0.25;
    double max_rot_vel = 0.5;    
    double workspace_r = 0.30; 

    double servo_lookahead = 0.1;
    double servo_gain = 300.0;
};

// --- AUTO BIAS CALIBRATION ---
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

// --- IMPEDANCE SETPOINT SCHEDULER ---
class ImpedanceTestScheduler {
    double timer = 0.0;
    double shift_duration = 3.0;  
    double wait_duration = 15.0;  
    double shift_dist = 0.10;     
    int last_stage = 0;

    std::string stage_names[6] = {
        "Target Shift +X (100mm)", "Target Shift -X (100mm)", 
        "Target Shift +Y (100mm)", "Target Shift -Y (100mm)", 
        "Target Shift +Z (100mm)", "Target Shift -Z (100mm)"
    };

public:
    Eigen::Vector3d getTargetOffset(double dt, const Eigen::Vector3d& p_actual_err) {
        timer += dt;
        double cycle = shift_duration + wait_duration; 
        int current_stage = (int)(timer / cycle);
        
        if (current_stage > last_stage && last_stage < 6) {
            std::cout << "\n\n======================================================" << std::endl;
            std::cout << " [IMPEDANCE REPORT] " << stage_names[last_stage] << " phase completed." << std::endl;
            std::cout << " Final physical error after 15s return (Ideal is 0.000 mm):" << std::endl;
            std::cout << " -> dX: " << std::fixed << std::setprecision(3) << std::setw(8) << p_actual_err.x() * 1000 << " mm" << std::endl;
            std::cout << " -> dY: " << std::fixed << std::setprecision(3) << std::setw(8) << p_actual_err.y() * 1000 << " mm" << std::endl;
            std::cout << " -> dZ: " << std::fixed << std::setprecision(3) << std::setw(8) << p_actual_err.z() * 1000 << " mm" << std::endl;
            std::cout << "======================================================\n\n" << std::endl;
            last_stage = current_stage;
        }

        Eigen::Vector3d p_offset = Eigen::Vector3d::Zero();
        std::string status = "WAITING (Target at Origin)";

        if (current_stage < 6) {
            double time_in_stage = timer - current_stage * cycle;
            if (time_in_stage < shift_duration) {
                status = "SHIFTING " + stage_names[current_stage];
                if (current_stage == 0) p_offset.x() = shift_dist;
                else if (current_stage == 1) p_offset.x() = -shift_dist;
                else if (current_stage == 2) p_offset.y() = shift_dist;
                else if (current_stage == 3) p_offset.y() = -shift_dist;
                else if (current_stage == 4) p_offset.z() = shift_dist;
                else if (current_stage == 5) p_offset.z() = -shift_dist;
            }
        } else {
            status = "ALL TESTS COMPLETE. Holding Origin.";
        }

        static int print_cd = 0;
        if (++print_cd > 50) { 
            std::cout << "\r[PROGRESS] " << std::fixed << std::setprecision(1) << timer << "s | " 
                      << std::setw(32) << std::left << status 
                      << " | Target Offset: " << std::setw(5) << p_offset.x()*1000 << " " 
                      << std::setw(5) << p_offset.y()*1000 << " " 
                      << std::setw(5) << p_offset.z()*1000 << " mm" << std::flush;
            print_cd = 0;
        }

        return p_offset;
    }
};

int main() {
    Config cfg;
    ForceBias bias_corrector;
    ImpedanceTestScheduler tester;
    UR16eKinematics kin_solver;
    
    std::string ip = "192.168.7.10"; 
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);

        std::cout << "======================================================\n";
        std::cout << ">>> AUTOMATED IMPEDANCE TEST (CLIK OPTIMIZED) <<<\n";
        std::cout << "WARNING: Robot will move 100mm automatically. Ensure clearance!\n";
        std::cout << "Starting automatic calibration in 2 seconds. HANDS OFF ROBOT!\n";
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

        std::cout << ">>> TEST INITIATED <<<" << std::endl;

        while (g_running) {
            auto t0 = std::chrono::steady_clock::now();

            std::vector<double> ft_raw = rtde_rx.getActualTCPForce();
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            std::vector<double> q_actual = rtde_rx.getActualQ();
            
            // --- ACTUAL TCP FEEDBACK ---
            Eigen::Vector3d p_actual(tcp_pose[0], tcp_pose[1], tcp_pose[2]);
            Eigen::Matrix3d R_actual = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
            Eigen::Quaterniond q_actual_quat(R_actual);

            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            Eigen::Vector3d G_tool = R_actual.transpose() * G_base;

            Eigen::Vector3d F_raw(ft_raw[0], ft_raw[1], ft_raw[2]);
            Eigen::Vector3d T_raw(ft_raw[3], ft_raw[4], ft_raw[5]);
            Eigen::Vector3d F_ext = F_raw - G_tool - bias_corrector.force_offset; 
            
            // 1. FILTER & DEADZONE
            f_filtered = cfg.filter_alpha * F_ext + (1.0 - cfg.filter_alpha) * f_filtered;
            double f_norm = f_filtered.norm();
            if (f_norm < cfg.deadzone) {
                f_filtered.setZero();
            } else {
                f_filtered = f_filtered * ((f_norm - cfg.deadzone) / f_norm);
            }

            // 2. IMPEDANCE DYNAMICS (VIRTUAL MASS)
            Eigen::Vector3d p_actual_err = p_actual - p_home;
            Eigen::Vector3d p_target = p_home + tester.getTargetOffset(cfg.dt, p_actual_err);
            Eigen::Vector3d impedance_err = p_virt - p_target;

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

            // =======================================================
            // 3. CLOSED-LOOP INVERSE KINEMATICS (CLIK)
            // =======================================================
            // Calculate drift between Virtual Mass and Actual Robot TCP
            Eigen::Vector3d p_drift = p_virt - p_actual;
            
            Eigen::Quaterniond q_drift_quat = q_virt * q_actual_quat.inverse();
            Eigen::AngleAxisd aa_drift(q_drift_quat);
            double ang_drift = aa_drift.angle();
            if (ang_drift > M_PI) ang_drift -= 2*M_PI; 
            if (ang_drift < -M_PI) ang_drift += 2*M_PI;
            Eigen::Vector3d w_drift = aa_drift.axis() * ang_drift;

            // Correct the twist sent to the IK solver
            Eigen::VectorXd twist(6);
            twist << v_lin.x() + cfg.K_clik * p_drift.x(), 
                     v_lin.y() + cfg.K_clik * p_drift.y(), 
                     v_lin.z() + cfg.K_clik * p_drift.z(), 
                     w_ang.x() + cfg.K_clik * w_drift.x(), 
                     w_ang.y() + cfg.K_clik * w_drift.y(), 
                     w_ang.z() + cfg.K_clik * w_drift.z();

            // 4. IK & SERVO
            Eigen::MatrixXd J(6,6);
            kin_solver.getJacobian(q_actual, J);
            Eigen::VectorXd q_dot = solveDLS(J, twist);
            q_target += q_dot * cfg.dt;

            std::vector<double> q_cmd_vec(6);
            for(int i=0; i<6; ++i) q_cmd_vec[i] = q_target(i);
            rtde_tx.servoJ(q_cmd_vec, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

            std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
        }

        std::cout << "\nStopping Sequence..." << std::endl;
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
./impedance_auto_test

*/