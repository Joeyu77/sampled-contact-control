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

// ==========================================
// TUNING SECTION (Modify parameters here)
// ==========================================
struct TuningParams {
    // === Optimized Parameters ===
    double M = 5.0;     
    
    // [Mod 1] Increase damping to eliminate rebound jitter
    double B = 55.0;    // Old: 40.0
    
    double K = 200.0;   // Keep unchanged; stiffness is perfect
    
    // [Mod 2] Double integral gain to eliminate final 0.5mm error
    double Ki = 120.0;  // Old: 60.0
    
    // Rotation parameters remain unchanged
    double M_rot = 0.5;
    double B_rot = 2.0;
    double K_rot = 20.0;
};
// ==========================================

const double DT = 0.008;

// Helper function to print joint states
void print_joints(const std::string& label, const std::vector<double>& q) {
    std::cout << label << " [ ";
    for(auto val : q) std::cout << std::fixed << std::setprecision(5) << val << " ";
    std::cout << "]" << std::endl;
}

// Helper function to print Cartesian pose
void print_pose(const std::string& label, const std::vector<double>& tcp) {
    std::cout << label << " XYZ: [" 
              << std::fixed << std::setprecision(5) << tcp[0] << ", " << tcp[1] << ", " << tcp[2] 
              << "] (m)" << std::endl;
}

Eigen::Quaterniond integrateQuaternion(const Eigen::Quaterniond& q, const Eigen::Vector3d& w, double dt) {
    Eigen::Quaterniond w_quat(0, w.x(), w.y(), w.z());
    Eigen::Quaterniond q_dot = w_quat * q;
    q_dot.coeffs() *= 0.5 * dt;
    Eigen::Quaterniond q_new;
    q_new.coeffs() = q.coeffs() + q_dot.coeffs();
    return q_new.normalized();
}

int main() {
    TuningParams p;
    std::string ip = "192.168.7.50";

    std::cout << "=== PARAMETER TUNING TEST ===" << std::endl;
    std::cout << "M=" << p.M << ", B=" << p.B << ", K=" << p.K << ", Ki=" << p.Ki << std::endl;
    std::cout << "Sequence: 1. Record Home -> 2. Push Up 5cm -> 3. Record Peak -> 4. Release -> 5. Record Final" << std::endl;

    try {
        ur_rtde::RTDEReceiveInterface rtde_receive(ip);
        ur_rtde::RTDEControlInterface rtde_control(ip);

        // --- 1. Record Initial State ---
        std::this_thread::sleep_for(std::chrono::seconds(1)); // Wait for data stability
        std::vector<double> start_q = rtde_receive.getActualQ();
        std::vector<double> start_tcp = rtde_receive.getActualTCPPose();
        
        std::cout << "\n--- [STEP 1] INITIAL STATE ---" << std::endl;
        print_joints("Start Joints:", start_q);
        print_pose  ("Start Pose:  ", start_tcp);

        // Set Target (Home)
        Eigen::Vector3d p_home(start_tcp[0], start_tcp[1], start_tcp[2]);
        Eigen::Vector3d rot_vec(start_tcp[3], start_tcp[4], start_tcp[5]);
        double angle = rot_vec.norm();
        Eigen::Quaterniond q_home = (angle < 1e-6) ? Eigen::Quaterniond::Identity() : Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec.normalized()));

        // Initialize Virtual Model
        Eigen::Vector3d p_virt = p_home;
        Eigen::Quaterniond q_virt = q_home;
        double v_lin_val = 0.0; // Implicitly for Z if needed, but using vectors below
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_ang = Eigen::Vector3d::Zero();
        Eigen::Vector3d error_sum = Eigen::Vector3d::Zero();

        std::cout << "\n>>> Applying Force Z+ (To move approx 5cm)..." << std::endl;
        
        // Calculate required upward force F = K * x
        // x = 0.05m, K = 200 => F = 10N
        double target_force = p.K * 0.05; 
        
        auto start_time = std::chrono::steady_clock::now();
        bool peak_recorded = false;

        while (true) {
            auto now = std::chrono::steady_clock::now();
            double t = std::chrono::duration<double>(now - start_time).count();
            if (t > 10.0) break; // Total test time 10 seconds

            // --- A. Define External Force (Force applied in first half, released in second) ---
            Eigen::Vector3d F_ext = Eigen::Vector3d::Zero();
            
            if (t < 4.0) {
                // Apply constant force for first 4s to make the robot float up
                F_ext[2] = target_force; 
            } else if (!peak_recorded) {
                // At t=4.0s, record the "Peak Offset" state
                std::vector<double> peak_q = rtde_receive.getActualQ();
                std::vector<double> peak_tcp = rtde_receive.getActualTCPPose();
                std::cout << "\n--- [STEP 2] PEAK DISPLACEMENT (t=4s) ---" << std::endl;
                print_joints("Peak Joints: ", peak_q);
                print_pose  ("Peak Pose:   ", peak_tcp);
                std::cout << ">>> Force Released! Returning Home..." << std::endl;
                peak_recorded = true;
            }

            // --- B. Admittance Calculation ---
            Eigen::Vector3d err_lin = p_virt - p_home;
            
            // Integral term (Intervenes strongly only when near target and force is released to prevent windup during movement)
            if (t > 4.0 && err_lin.norm() < 0.05) {
                error_sum += err_lin * DT;
            }
            // Integral limit (Anti-Windup)
            double int_limit = 5.0 / p.Ki;
            if (error_sum.norm() > int_limit) error_sum = error_sum.normalized() * int_limit;

            Eigen::Vector3d force_spring = -p.K * err_lin;
            Eigen::Vector3d force_damping = -p.B * v_lin;
            Eigen::Vector3d force_integral = -p.Ki * error_sum;

            Eigen::Vector3d a_lin = (F_ext + force_spring + force_damping + force_integral) / p.M;
            v_lin += a_lin * DT;
            p_virt += v_lin * DT;

            // Rotation (Stay in place)
            Eigen::Quaterniond q_rel = q_virt * q_home.inverse();
            Eigen::AngleAxisd aa(q_rel);
            double angle_err = aa.angle(); // Logic for wrap omitted for brevity as rotation is zeroed
            Eigen::Vector3d err_rot = aa.axis() * angle_err;
            Eigen::Vector3d alpha_rot = (Eigen::Vector3d::Zero() - p.B_rot * v_ang - p.K_rot * err_rot) / p.M_rot;
            v_ang += alpha_rot * DT;
            q_virt = integrateQuaternion(q_virt, v_ang, DT);

            // --- C. Control Loop ---
            std::vector<double> real_q = rtde_receive.getActualQ();
            std::vector<double> real_tcp = rtde_receive.getActualTCPPose();
            Eigen::Vector3d p_real(real_tcp[0], real_tcp[1], real_tcp[2]);

            // Drift correction: bridge the gap between virtual model and real robot
            Eigen::Vector3d drift = p_virt - p_real;
            Eigen::VectorXd twist_cmd(6);
            twist_cmd.head<3>() = v_lin + 5.0 * drift; // Strong drift correction
            twist_cmd.tail<3>() = v_ang;

            Eigen::MatrixXd J = UR3Kinematics::getJacobian(real_q);
            Eigen::VectorXd qd_eigen = TaskJointMapping::mapTwistToJointVel(J, twist_cmd);

            // Safety limit
            std::vector<double> qd_vec(6);
            for(int i=0; i<6; ++i) {
                if(std::abs(qd_eigen(i)) > 1.0) qd_eigen(i) = (qd_eigen(i)>0 ? 1.0 : -1.0);
                qd_vec[i] = qd_eigen(i);
            }
            rtde_control.speedJ(qd_vec, 0.5, DT);
            
            // Simple Logging
            if (int(t/DT) % 50 == 0) {
                if (t < 4.0) std::cout << "t=" << std::fixed << std::setprecision(1) << t << " | Moving Up... Err=" << err_lin.norm()*1000 << "mm" << std::endl;
                else std::cout << "t=" << t << " | Returning... Err=" << err_lin.norm()*1000 << "mm" << std::endl;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }

        rtde_control.speedStop();
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // --- 3. Record Final State ---
        std::vector<double> end_q = rtde_receive.getActualQ();
        std::vector<double> end_tcp = rtde_receive.getActualTCPPose();
        
        std::cout << "\n--- [STEP 3] FINAL STATE ---" << std::endl;
        print_joints("Final Joints:", end_q);
        print_pose  ("Final Pose:  ", end_tcp);

        // --- 4. Automatic Diagnosis Report ---
        std::cout << "\n==========================================" << std::endl;
        std::cout << "           TUNING DIAGNOSIS REPORT        " << std::endl;
        std::cout << "==========================================" << std::endl;
        
        // Calculate Cartesian Error
        double pos_error = (Eigen::Vector3d(end_tcp[0], end_tcp[1], end_tcp[2]) - p_home).norm();
        std::cout << "Position Error: " << (pos_error * 1000.0) << " mm" << std::endl;
        
        // Calculate Maximum Joint Drift
        double max_joint_err = 0;
        for(int i=0; i<6; ++i) {
            double err = std::abs(end_q[i] - start_q[i]);
            if(err > max_joint_err) max_joint_err = err;
        }
        std::cout << "Max Joint Drift: " << max_joint_err << " rad" << std::endl;

        std::cout << "------------------------------------------" << std::endl;
        if (pos_error < 0.0005) { // < 0.5mm
            std::cout << "RESULT: [PERFECT] System is tuned well." << std::endl;
        } else if (pos_error < 0.002) { // < 2mm
            std::cout << "RESULT: [GOOD] Acceptable for soft tasks." << std::endl;
            std::cout << "ADVICE: Increase Ki slightly to fix small error." << std::endl;
        } else {
            std::cout << "RESULT: [BAD] Steady state error is too high." << std::endl;
            std::cout << "ADVICE: Ki is too low, or K is too small." << std::endl;
        }

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    }
    return 0;
}