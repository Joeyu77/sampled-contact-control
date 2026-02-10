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

// ==========================================
// ROBUST STABILITY PARAMETERS
// ==========================================
struct TuningParams {

    double M = 8.0;     
    double B = 80.0;    
    double K = 200.0;   
    
    double Ki = 100.0;  

    // Rotation parameters
    double M_rot = 0.8;
    double B_rot = 5.0; 
    double K_rot = 20.0;
    
    // [CRITICAL FIX] Max velocity limit (Physical safety baseline)
    double max_linear_vel = 0.15; // 15 cm/s
};

const double DT = 0.008;

Eigen::Quaterniond integrateQuaternion(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_quat(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_quat * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

void print_log(double t, const Eigen::Vector3d& pos, double err, const std::string& status) {
    std::cout << "[LOG] t=" << std::fixed << std::setprecision(1) << t << "s | "
              << status << " | "
              << "XYZ: [" << std::setprecision(3) << pos.x() << ", " << pos.y() << ", " << pos.z() << "] "
              << "| Err: " << std::setprecision(1) << (err * 1000.0) << " mm" << std::endl;
}

int main() {
    TuningParams p;
    std::string ip = "192.168.7.50";

    std::cout << "=== ROBUST SUDDEN RELEASE TEST ===" << std::endl;
    std::cout << "Fix Applied: Reduced 'Drift Gain' to prevent controller overshoot." << std::endl;

    try {
        ur_rtde::RTDEReceiveInterface rtde_receive(ip);
        ur_rtde::RTDEControlInterface rtde_control(ip);

        // 1. Initialization
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::vector<double> start_tcp = rtde_receive.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d rot_vec(start_tcp[3], start_tcp[4], start_tcp[5]);
        double angle = rot_vec.norm();
        Eigen::Quaterniond q_home = (angle < 1e-6) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec.normalized()));

        std::cout << "[INIT] Home recorded: " << p_home.transpose() << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(2));

        // Virtual model
        Eigen::Vector3d p_virt = p_home;
        Eigen::Quaterniond q_virt = q_home;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_ang = Eigen::Vector3d::Zero();
        Eigen::Vector3d error_sum = Eigen::Vector3d::Zero();

        // Apply force: 12N
        Eigen::Vector3d target_force(12.0, -12.0, 12.0); 
        Eigen::Vector3d target_torque(0.5, 0.5, 1.5);

        auto start_time = std::chrono::steady_clock::now();
        double last_log_time = -1.0;

        while (true) {
            auto now = std::chrono::steady_clock::now();
            double t = std::chrono::duration<double>(now - start_time).count();
            if (t > 12.0) break; 

            // --- A. Sudden Release Logic (Step Input) ---
            Eigen::Vector3d F_ext = Eigen::Vector3d::Zero();
            Eigen::Vector3d T_ext = Eigen::Vector3d::Zero();
            std::string status = "HOLDING";

            if (t < 4.0) {
                double ramp = std::min(1.0, t * 0.5); 
                F_ext = target_force * ramp;
                T_ext = target_torque * ramp;
                status = "PUSHING";
            } 
            else {
                // Reset to zero instantly!
                F_ext = Eigen::Vector3d::Zero();
                T_ext = Eigen::Vector3d::Zero();
                status = "RETURN ";
            }

            // --- B. Admittance Dynamics ---
            Eigen::Vector3d err_lin = p_virt - p_home;
            
            // [FIX 1] Integral engagement condition stricter: activate only when error < 1cm
            // Prevent integrator chaos during high-speed rebound
            if (t > 4.0 && err_lin.norm() < 0.01) {
                error_sum += err_lin * DT;
            } else {
                error_sum.setZero(); // Reset integral when distance is large
            }
            double int_limit = 5.0 / p.Ki; 
            if (error_sum.norm() > int_limit) error_sum = error_sum.normalized() * int_limit;

            Eigen::Vector3d f_spring = -p.K * err_lin;
            Eigen::Vector3d f_damping = -p.B * v_lin;
            Eigen::Vector3d f_integral = -p.Ki * error_sum;

            Eigen::Vector3d a_lin = (F_ext + f_spring + f_damping + f_integral) / p.M;
            v_lin += a_lin * DT;
            
            // Velocity Clamping (Virtual limit)
            if (v_lin.norm() > p.max_linear_vel) {
                v_lin = v_lin.normalized() * p.max_linear_vel;
            }
            p_virt += v_lin * DT;

            // Rotation
            Eigen::Quaterniond q_rel = q_virt * q_home.inverse();
            Eigen::AngleAxisd aa(q_rel);
            double angle_err = aa.angle();
            if (angle_err > M_PI) angle_err -= 2*M_PI;
            if (angle_err < -M_PI) angle_err += 2*M_PI;
            Eigen::Vector3d err_rot = aa.axis() * angle_err;
            
            Eigen::Vector3d alpha_rot = (T_ext - p.K_rot*err_rot - p.B_rot*v_ang) / p.M_rot;
            v_ang += alpha_rot * DT;
            q_virt = integrateQuaternion(q_virt, v_ang, DT);

            // --- C. Control Mapping (Critical Fix Area) ---
            std::vector<double> real_q = rtde_receive.getActualQ();
            std::vector<double> real_tcp = rtde_receive.getActualTCPPose();
            Eigen::Vector3d p_real(real_tcp[0], real_tcp[1], real_tcp[2]);

            // [FIX 2] Reduce drift compensation gain (Drift Gain)
            // Previously 5.0, too aggressive, causing overshoot.
            // Now changed to 1.0, letting physical robot smoothly follow virtual point, allowing momentary lag.
            Eigen::Vector3d drift = p_virt - p_real;
            Eigen::VectorXd twist_cmd(6);
            twist_cmd.head<3>() = v_lin + 1.0 * drift; 
            twist_cmd.tail<3>() = v_ang;

            Eigen::MatrixXd J = UR3Kinematics::getJacobian(real_q);
            Eigen::VectorXd qd_eigen = TaskJointMapping::mapTwistToJointVel(J, twist_cmd);

            // Joint velocity safety lock
            std::vector<double> qd_vec(6);
            for(int i=0; i<6; ++i) {
                if (std::abs(qd_eigen(i)) > 1.0) qd_eigen(i) = (qd_eigen(i)>0 ? 1.0 : -1.0);
                qd_vec[i] = qd_eigen(i);
            }
            rtde_control.speedJ(qd_vec, 0.5, DT);

            // Log
            if (t - last_log_time >= 1.0) {
                print_log(t, p_real, (p_real - p_home).norm(), status);
                last_log_time = t;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }

        rtde_control.speedStop();
        
        // Final Result
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::vector<double> end_tcp = rtde_receive.getActualTCPPose();
        Eigen::Vector3d final_p(end_tcp[0], end_tcp[1], end_tcp[2]);
        std::cout << ">>> FINAL ERROR: " << ((final_p - p_home).norm() * 1000.0) << " mm" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << std::endl;
    }
    return 0;
}