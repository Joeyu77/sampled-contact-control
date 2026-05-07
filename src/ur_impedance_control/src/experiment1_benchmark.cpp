/**
 * ================================================================================================
 * Experiment 1: 3D Workspace 8-Corner Impedance Benchmark (Virtual Setpoint Method)
 *
 * * Logic based purely on impedance_auto_test.cpp:
 * The robot is "pulled" to 8 corners and 4 rotations purely by moving the 
 * virtual impedance setpoint (p_offset, q_offset), rather than using moveL.
 *
 * Output CSV files (saved in build/):
 * exp1_SOFT_data.csv, exp1_MEDIUM_data.csv, exp1_HARD_data.csv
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
#include <string>
#include <chrono>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "ur16e_kinematics.hpp"

using namespace ur_rtde;

std::atomic<bool> g_running(true);
void signal_handler(int) {
    g_running = false;
    std::cout << "\n[STOP] Ctrl+C received. Terminating safely...\n";
}

// ══════════════════════════════════════════════════════════════════════════════
// Math helpers
// ══════════════════════════════════════════════════════════════════════════════
static const double DEG = M_PI / 180.0;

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
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(6, 6);
    return J_t * (JJt + lambda * lambda * I).inverse() * twist;
}

// ══════════════════════════════════════════════════════════════════════════════
// Configuration
// ══════════════════════════════════════════════════════════════════════════════
struct Profile {
    std::string name;
    double M_pos, B_pos, K_pos;
    double M_rot, B_rot, K_rot;
    double K_clik;
};

struct FixedConfig {
    double dt              = 0.008; 
    double tool_mass       = 0.0;
    double filter_alpha    = 0.2;
    double deadzone_f      = 2.5;
    double deadzone_t      = 1.0;
    
    double max_lin_vel     = 0.50; 
    double max_rot_vel     = 0.50;
    double workspace_r     = 0.60;
    double servo_lookahead = 0.1;
    double servo_gain      = 300.0;

    // Based on user's auto_test timing
    double shift_duration  = 4.0;  // 4s to pull to the corner
    double wait_duration   = 15.0; // 15s to return to origin and settle

    // 15cm displacement on X, Y, Z for 3D Box
    double d_xy  = 0.15; 
    double d_z   = 0.15;
    double d_ang = 25.0 * DEG; 

    double reset_vel  = 0.5;
    double reset_acc  = 0.5;

    // Home Joint Position (from IMG_4321, elbow is +90)
    std::vector<double> home_joints = {
         90.0 * DEG, -90.0 * DEG, 90.0 * DEG, -90.0 * DEG, -90.0 * DEG, 0.0 * DEG    
    };
};

std::string stageName(int stage) {
    static const std::string names[12] = {
        "Trans: +X +Y +Z", "Trans: +X +Y -Z", "Trans: +X -Y +Z", "Trans: +X -Y -Z",
        "Trans: -X +Y +Z", "Trans: -X +Y -Z", "Trans: -X -Y +Z", "Trans: -X -Y -Z",
        "Rot: +Rx +Ry +Rz", "Rot: -Rx +Ry -Rz", "Rot: -Rx -Ry +Rz", "Rot: +Rx -Ry -Rz"
    };
    return (stage >= 0 && stage < 12) ? names[stage] : "Done";
}

void getStageTarget(int stage, const FixedConfig& cfg, Eigen::Vector3d& p_offset, Eigen::Quaterniond& q_offset) {
    p_offset.setZero();
    q_offset = Eigen::Quaterniond::Identity();
    const double da = cfg.d_ang, dxy = cfg.d_xy, dz = cfg.d_z;
    using AA = Eigen::AngleAxisd;
    using V3 = Eigen::Vector3d;

    switch (stage) {
        case 0: p_offset <<  dxy,  dxy,  dz; break;
        case 1: p_offset <<  dxy,  dxy, -dz; break;
        case 2: p_offset <<  dxy, -dxy,  dz; break;
        case 3: p_offset <<  dxy, -dxy, -dz; break;
        case 4: p_offset << -dxy,  dxy,  dz; break;
        case 5: p_offset << -dxy,  dxy, -dz; break;
        case 6: p_offset << -dxy, -dxy,  dz; break;
        case 7: p_offset << -dxy, -dxy, -dz; break;
        case 8:  q_offset = AA( da, V3::UnitX()) * AA( da, V3::UnitY()) * AA( da, V3::UnitZ()); break;
        case 9:  q_offset = AA(-da, V3::UnitX()) * AA( da, V3::UnitY()) * AA(-da, V3::UnitZ()); break;
        case 10: q_offset = AA(-da, V3::UnitX()) * AA(-da, V3::UnitY()) * AA( da, V3::UnitZ()); break;
        case 11: q_offset = AA( da, V3::UnitX()) * AA(-da, V3::UnitY()) * AA(-da, V3::UnitZ()); break;
        default: break;
    }
}

// ══════════════════════════════════════════════════════════════════════════════
// Bias Calibration
// ══════════════════════════════════════════════════════════════════════════════
struct ForceBias {
    Eigen::Vector3d f = Eigen::Vector3d::Zero();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();

    void calibrate(RTDEReceiveInterface& rx, const FixedConfig& cfg, int samples=100) {
        std::cout << "[CALIB] Measuring environmental bias for " << samples * 10 << "ms...\n";
        Eigen::Vector3d f_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d t_sum = Eigen::Vector3d::Zero();
        for(int i = 0; i < samples; ++i) {
            auto ft = rx.getActualTCPForce();
            auto tcp = rx.getActualTCPPose();
            Eigen::Vector3d f_raw(ft[0], ft[1], ft[2]);
            Eigen::Vector3d t_raw(ft[3], ft[4], ft[5]);
            Eigen::Matrix3d R = rvToMatrix({tcp[3], tcp[4], tcp[5]});
            Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
            f_sum += (f_raw - R.transpose() * G_base);
            t_sum += t_raw;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        f = f_sum / samples;
        t = t_sum / samples;
        std::cout << "[CALIB] F bias: " << f.transpose() << " N\n";
    }
};

// ══════════════════════════════════════════════════════════════════════════════
// Run Profile (12 Stages)
// ══════════════════════════════════════════════════════════════════════════════
bool runProfile(RTDEReceiveInterface& rx, RTDEControlInterface& tx,
                const Profile& prof, const FixedConfig& cfg,
                const ForceBias& bias, UR16eKinematics& kin,
                const std::string& csv_path)
{
    std::cout << "\n======================================================\n";
    std::cout << " EXECUTING PROFILE: " << prof.name << "\n";
    std::cout << "======================================================\n";

    std::ofstream csv(csv_path);
    if (!csv.is_open()) return false;
    
    // Write CSV Header
    csv << "timer_s,stage,stage_name,phase,dx_mm,dy_mm,dz_mm,drx_deg,dry_deg,drz_deg,pos_err_mm,rot_err_deg,fx_filt,fy_filt,fz_filt,f_norm\n";

    // 1. Move to Home
    std::cout << "[HOME] Resetting to home position...\n";
    tx.moveJ(cfg.home_joints, cfg.reset_vel, cfg.reset_acc);
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // Fetch initial parameters
    auto tcp_start = rx.getActualTCPPose();
    Eigen::Vector3d p_home(tcp_start[0], tcp_start[1], tcp_start[2]);
    Eigen::Vector3d rot_vec_start(tcp_start[3], tcp_start[4], tcp_start[5]);
    double angle = rot_vec_start.norm();
    Eigen::Quaterniond q_home = (angle > 1e-6) ? Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec_start.normalized())) : Eigen::Quaterniond::Identity();

    Eigen::Vector3d p_virt = p_home;
    Eigen::Quaterniond q_virt = q_home;
    Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
    Eigen::Vector3d w_ang = Eigen::Vector3d::Zero();
    Eigen::Vector3d f_filtered = Eigen::Vector3d::Zero();
    Eigen::Vector3d t_filtered = Eigen::Vector3d::Zero();

    auto q_curr_vec = rx.getActualQ();
    Eigen::VectorXd q_target = Eigen::Map<Eigen::VectorXd>(q_curr_vec.data(), 6);

    double cycle_duration = cfg.shift_duration + cfg.wait_duration;
    double total_duration = 12 * cycle_duration;
    double timer = 0.0;
    int last_stage = -1;
    int log_counter = 0;

    std::cout << ">>> TEST INITIATED <<<\n";

    while (g_running && timer < total_duration) {
        auto t0 = std::chrono::steady_clock::now();

        auto ft_raw = rx.getActualTCPForce();
        auto tcp_pose = rx.getActualTCPPose();
        auto q_actual = rx.getActualQ();
        
        Eigen::Vector3d p_actual(tcp_pose[0], tcp_pose[1], tcp_pose[2]);
        Eigen::Matrix3d R_actual = rvToMatrix({tcp_pose[3], tcp_pose[4], tcp_pose[5]});
        Eigen::Quaterniond q_actual_quat(R_actual);

        // Filter and Deadzone for Forces
        Eigen::Vector3d G_base(0, 0, -cfg.tool_mass * 9.81);
        Eigen::Vector3d G_tool = R_actual.transpose() * G_base;
        Eigen::Vector3d F_ext(ft_raw[0] - G_tool.x() - bias.f.x(), ft_raw[1] - G_tool.y() - bias.f.y(), ft_raw[2] - G_tool.z() - bias.f.z());
        Eigen::Vector3d T_ext(ft_raw[3] - bias.t.x(), ft_raw[4] - bias.t.y(), ft_raw[5] - bias.t.z());
        
        f_filtered = cfg.filter_alpha * F_ext + (1.0 - cfg.filter_alpha) * f_filtered;
        t_filtered = cfg.filter_alpha * T_ext + (1.0 - cfg.filter_alpha) * t_filtered;
        double f_norm = f_filtered.norm(), t_norm = t_filtered.norm();

        Eigen::Vector3d f_dz = Eigen::Vector3d::Zero();
        if (f_norm >= cfg.deadzone_f) { f_dz = f_filtered * ((f_norm - cfg.deadzone_f) / f_norm); }
        Eigen::Vector3d t_dz = Eigen::Vector3d::Zero();
        if (t_norm >= cfg.deadzone_t) { t_dz = t_filtered * ((t_norm - cfg.deadzone_t) / t_norm); }

        // Determine current stage based on timer
        int current_stage = (int)(timer / cycle_duration);
        double time_in_stage = timer - current_stage * cycle_duration;
        bool is_shifting = (time_in_stage < cfg.shift_duration);
        std::string phase = is_shifting ? "shifting" : "release"; // Calling it 'release' for plotting consistency

        if (current_stage != last_stage) {
            std::cout << "\n[STAGE " << current_stage + 1 << "/12] " << stageName(current_stage) << "\n";
            last_stage = current_stage;
        }

        // Set Target Position/Orientation (The "Attractor")
        Eigen::Vector3d p_offset = Eigen::Vector3d::Zero();
        Eigen::Quaterniond q_offset = Eigen::Quaterniond::Identity();
        
        if (is_shifting) {
            getStageTarget(current_stage, cfg, p_offset, q_offset);
        }

        Eigen::Vector3d p_target = p_home + p_offset;
        Eigen::Quaterniond q_target_ori = q_offset * q_home;

        // Impedance Control Dynamics (Being pulled to p_target)
        Eigen::Vector3d impedance_err = p_virt - p_target;
        Eigen::Vector3d acc_lin = (f_dz - prof.B_pos * v_lin - prof.K_pos * impedance_err) / prof.M_pos;
        v_lin += acc_lin * cfg.dt;

        Eigen::Quaterniond q_err = q_virt * q_target_ori.inverse();
        Eigen::AngleAxisd aa_err(q_err);
        double ang_err = aa_err.angle();
        if (ang_err > M_PI) ang_err -= 2*M_PI; 
        if (ang_err < -M_PI) ang_err += 2*M_PI;
        
        Eigen::Vector3d rot_spring_torque = aa_err.axis() * ang_err * prof.K_rot; 
        Eigen::Vector3d acc_rot = (t_dz - prof.B_rot * w_ang - rot_spring_torque) / prof.M_rot;
        w_ang += acc_rot * cfg.dt;

        if (v_lin.norm() > cfg.max_lin_vel) v_lin = v_lin.normalized() * cfg.max_lin_vel;
        if (w_ang.norm() > cfg.max_rot_vel) w_ang = w_ang.normalized() * cfg.max_rot_vel;

        p_virt += v_lin * cfg.dt;
        q_virt = integrateQuat(q_virt, w_ang, cfg.dt);

        if ((p_virt - p_home).norm() > cfg.workspace_r) {
            p_virt = p_home + (p_virt - p_home).normalized() * cfg.workspace_r;
            v_lin.setZero();
        }

        // CLIK
        Eigen::AngleAxisd aa_drift(q_virt * q_actual_quat.inverse());
        double ang_drift = aa_drift.angle();
        if (ang_drift > M_PI) ang_drift -= 2*M_PI; 
        if (ang_drift < -M_PI) ang_drift += 2*M_PI;
        Eigen::Vector3d w_drift = aa_drift.axis() * ang_drift;

        Eigen::VectorXd twist(6);
        twist << v_lin.x() + prof.K_clik * (p_virt.x() - p_actual.x()), 
                 v_lin.y() + prof.K_clik * (p_virt.y() - p_actual.y()), 
                 v_lin.z() + prof.K_clik * (p_virt.z() - p_actual.z()), 
                 w_ang.x() + prof.K_clik * w_drift.x(), 
                 w_ang.y() + prof.K_clik * w_drift.y(), 
                 w_ang.z() + prof.K_clik * w_drift.z();

        Eigen::MatrixXd J(6,6);
        kin.getJacobian(q_actual, J);
        q_target += solveDLS(J, twist) * cfg.dt;

        std::vector<double> q_cmd_vec(6);
        for(int i=0; i<6; ++i) q_cmd_vec[i] = q_target(i);
        tx.servoJ(q_cmd_vec, 0.0, 0.0, cfg.dt, cfg.servo_lookahead, cfg.servo_gain);

        // Logging metrics
        Eigen::Vector3d dp = p_actual - p_home;
        double pos_err_mm = dp.norm() * 1000.0;
        
        Eigen::AngleAxisd aa_act(q_actual_quat * q_home.inverse());
        double a_act = aa_act.angle();
        if(a_act > M_PI) a_act -= 2*M_PI;
        if(a_act < -M_PI) a_act += 2*M_PI;
        Eigen::Vector3d dr = aa_act.axis() * a_act;
        double rot_err_deg = std::abs(a_act) * 180.0 / M_PI;

        if (++log_counter % 2 == 0) {
            // Write CSV line matching plotting format
            // trial,direction,phase,t_rel_s,dx_mm,dy_mm,dz_mm,drx_deg,dry_deg,drz_deg,pos_err_mm,rot_err_deg,fx_filt,fy_filt,fz_filt,f_norm
            csv << std::fixed << std::setprecision(4)
                << current_stage << "," << stageName(current_stage) << "," << phase << "," << time_in_stage << ","
                << dp.x()*1000.0 << "," << dp.y()*1000.0 << "," << dp.z()*1000.0 << ","
                << dr.x()*180.0/M_PI << "," << dr.y()*180.0/M_PI << "," << dr.z()*180.0/M_PI << ","
                << pos_err_mm << "," << rot_err_deg << ","
                << f_dz.x() << "," << f_dz.y() << "," << f_dz.z() << "," << f_norm << "\n";
        }

        if (log_counter % 62 == 0) {
            std::cout << "\r    Progress: " << std::setw(5) << std::setprecision(1) << timer << "s | Err: " << std::setw(6) << std::setprecision(2) << pos_err_mm << " mm" << std::flush;
        }

        timer += cfg.dt;
        std::this_thread::sleep_until(t0 + std::chrono::milliseconds((int)(cfg.dt*1000)));
    }

    tx.servoStop();
    std::cout << "\n[SAVED] " << csv_path << "\n";
    csv.close();
    return g_running.load();
}

int main() {
    std::signal(SIGINT, signal_handler);
    const std::string IP = "192.168.7.10";

// Profile array: name, M_pos, B_pos, K_pos, M_rot, B_rot, K_rot, K_clik
    std::vector<Profile> profiles = {
        {"SOFT",    2.0,   18.0,   40.0,   0.5,   3.0,   4.0,  0.5},
        {"MEDIUM",  2.0,   24.0,   70.0,   0.5,   4.0,   7.0,  1.0},
        {"HARD",    2.0,   36.0,  160.0,   0.5,   6.0,  16.0,  1.5},
    };

    FixedConfig C;
    UR16eKinematics kin;

    std::cout << "====================================================================\n";
    std::cout << " Experiment 1: 3D Workspace 8-Corner Impedance Benchmark\n";
    std::cout << " Box Size: 30x30x30 cm (+/- 15cm on X, Y, Z)\n";
    std::cout << " Method: Virtual Setpoint Pulling (Based on pure impedance tracking)\n";
    std::cout << " Profiles: SOFT -> MEDIUM -> HARD\n";
    std::cout << " ENSURE CLEARANCE BEFORE STARTING!\n";
    std::cout << " Press ENTER to begin.\n";
    std::cout << "====================================================================\n";
    std::cin.get();

    try {
        RTDEReceiveInterface rx(IP);
        RTDEControlInterface tx(IP);

        tx.zeroFtSensor();
        std::this_thread::sleep_for(std::chrono::seconds(1));

        std::cout << "[INIT] Moving to home and calibrating bias...\n";
        tx.moveJ(C.home_joints, C.reset_vel, C.reset_acc);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        ForceBias bias;
        bias.calibrate(rx, C);

        for (const auto& p : profiles) {
            if (!g_running) break;
            
            // Wait between profiles
            if (p.name != profiles[0].name) {
                std::cout << "\n[PAUSE] Waiting 5 seconds before next profile...\n";
                std::this_thread::sleep_for(std::chrono::seconds(5));
            }
            
            runProfile(rx, tx, p, C, bias, kin, "exp1_" + p.name + "_data.csv");
        }

        tx.servoStop();
        tx.stopScript();

    } catch (std::exception& e) { std::cerr << "CRITICAL ERROR: " << e.what() << "\n"; return 1; }

    std::cout << "\n====================================================================\n";
    std::cout << " Experiment 1 complete. CSV files saved.\n";
    std::cout << "====================================================================\n";
    return 0;
}