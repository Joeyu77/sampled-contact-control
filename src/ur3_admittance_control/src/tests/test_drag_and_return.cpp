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

// === Admittance Parameters (Spring Return) ===
struct AdmittanceParams {
    // Return behavior:
    // High K = Strong spring (returns fast)
    // High B = Honey-like (returns slow and smooth)
    double M = 5.0;     
    double B = 40.0;    
    double K = 100.0;   
    
    // Rotation
    double M_rot = 0.5;
    double B_rot = 2.0;
    double K_rot = 10.0;
};

const double DT = 0.008;

// Helper: Integrate Quaternion
Eigen::Quaterniond integrateQuaternion(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_quat(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_quat * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

int main() {
    std::string robot_ip = "192.168.7.50";
    AdmittanceParams p;

    std::cout << "=== Interactive Test: Drag & Return ===" << std::endl;
    std::cout << "1. Robot will enter FREE DRIVE mode." << std::endl;
    std::cout << "2. You assume manual control and drag the robot." << std::endl;
    std::cout << "3. After 8 seconds, robot locks and springs back home." << std::endl;

    try {
        ur_rtde::RTDEReceiveInterface rtde_receive(robot_ip);
        ur_rtde::RTDEControlInterface rtde_control(robot_ip);

        // --- Step 1: Record Home Position ---
        std::vector<double> start_tcp = rtde_receive.getActualTCPPose();
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d rot_vec(start_tcp[3], start_tcp[4], start_tcp[5]);
        double angle = rot_vec.norm();
        Eigen::Quaterniond q_home = (angle < 1e-6) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec.normalized()));

        std::cout << "[HOME] Position Recorded." << std::endl;
        std::cout << "       Ready to enable Free Drive in 3 seconds..." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(3));

        // --- Step 2: Enable Free Drive (Manual Move) ---
        std::cout << ">>> FREE DRIVE ENABLED! Move the robot now! <<<" << std::endl;
        rtde_control.teachMode(); // Unlock brakes logic

        // Allow user 8 seconds to move it
        for(int i=8; i>0; --i) {
            std::cout << "Time remaining: " << i << "s" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }

        // --- Step 3: Disable Free Drive & Sync ---
        rtde_control.endTeachMode(); // Lock position
        std::cout << ">>> LOCKED. Preparing to Return... <<<" << std::endl;
        
        // Critical Safety Step: 
        // Sync the Virtual Model to the CURRENT position (where you dragged it).
        // If we don't do this, the robot might jerk violently.
        std::vector<double> curr_tcp = rtde_receive.getActualTCPPose();
        Eigen::Vector3d p_current(curr_tcp[0], curr_tcp[1], curr_tcp[2]);
        Eigen::Vector3d r_curr(curr_tcp[3], curr_tcp[4], curr_tcp[5]);
        double a_curr = r_curr.norm();
        Eigen::Quaterniond q_current = (a_curr < 1e-6) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(a_curr, r_curr.normalized()));

        // Virtual Model starts at the DRAGGED position
        Eigen::Vector3d p_virt = p_current;
        Eigen::Quaterniond q_virt = q_current;
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_ang = Eigen::Vector3d::Zero();

        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Brief pause

        // --- Step 4: Admittance Return Loop ---
        std::cout << "[AUTO] Springing back to Home..." << std::endl;
        auto start_time = std::chrono::steady_clock::now();

        while (true) {
            // Check exit condition (Time limit or Convergence)
            auto now = std::chrono::steady_clock::now();
            double t = std::chrono::duration<double>(now - start_time).count();
            if (t > 15.0) break; // Safety timeout

            // 1. Calculate Error (Current Virt - Home)
            Eigen::Vector3d err_lin = p_virt - p_home;
            
            // Check if we are close enough to stop
            if (err_lin.norm() < 0.002 && v_lin.norm() < 0.005) {
                std::cout << "[FINISHED] Arrived at Home." << std::endl;
                break;
            }

            // Orientation Error
            Eigen::Quaterniond q_rel = q_virt * q_home.inverse();
            Eigen::AngleAxisd aa(q_rel);
            double angle_err = aa.angle();
            if (angle_err > M_PI) angle_err -= 2*M_PI;
            if (angle_err < -M_PI) angle_err += 2*M_PI;
            Eigen::Vector3d err_rot = aa.axis() * angle_err;

            // 2. Dynamics: 0 = Ma + Bv + Kx (Free vibration response)
            // Note: F_ext is ZERO here because we are letting it spring back naturally
            Eigen::Vector3d a_lin = (Eigen::Vector3d::Zero() - p.B * v_lin - p.K * err_lin) / p.M;
            v_lin += a_lin * DT;
            p_virt += v_lin * DT;

            Eigen::Vector3d alpha_rot = (Eigen::Vector3d::Zero() - p.B_rot * v_ang - p.K_rot * err_rot) / p.M_rot;
            v_ang += alpha_rot * DT;
            q_virt = integrateQuaternion(q_virt, v_ang, DT);

            // 3. Mapping to Robot
            std::vector<double> real_q = rtde_receive.getActualQ();
            std::vector<double> real_tcp = rtde_receive.getActualTCPPose();
            Eigen::Vector3d p_real_pos(real_tcp[0], real_tcp[1], real_tcp[2]);

            // Feed-forward drift correction
            Eigen::Vector3d drift = p_virt - p_real_pos;
            Eigen::VectorXd twist_cmd(6);
            twist_cmd.head<3>() = v_lin + 2.0 * drift;
            twist_cmd.tail<3>() = v_ang;

            Eigen::MatrixXd J = UR3Kinematics::getJacobian(real_q);
            Eigen::VectorXd qd_eigen = TaskJointMapping::mapTwistToJointVel(J, twist_cmd);

            // Safety Clamps
            std::vector<double> qd_vec(6);
            for(int i=0; i<6; ++i) {
                if (std::abs(qd_eigen(i)) > 1.0) qd_eigen(i) = (qd_eigen(i)>0 ? 1.0 : -1.0);
                qd_vec[i] = qd_eigen(i);
            }

            rtde_control.speedJ(qd_vec, 0.5, DT);

            // Logging
            if (int(t/DT) % 20 == 0) {
                std::cout << "Dist to Home: " << std::fixed << std::setprecision(1) << (err_lin.norm()*1000) << " mm" << std::endl;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }

        rtde_control.speedStop();
        std::cout << "[DONE] Test Complete." << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << std::endl;
        return 1;
    }
    return 0;
}