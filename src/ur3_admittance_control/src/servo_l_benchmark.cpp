#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <csignal>
#include <atomic>
#include <Eigen/Dense>

using namespace ur_rtde;

// Global Stop Flag
std::atomic<bool> g_running(true);
void signal_handler(int signum) {
    g_running = false;
    std::cout << "\n[STOP] Signal Caught. Stopping...\n";
}

// --- CONFIGURATION ---
struct Config {
    // Heavy & Damped Physics (Prevent Oscillation)
    double M = 10.0;     // High Mass = Slow to accelerate
    double B = 200.0;    // High Damping = No Overshoot (Crucial!)
    double K = 100.0;    // Moderate Stiffness

    // Deadzones
    double force_deadzone = 10.0;  // 10N ~ 1kg (High threshold)
    double torque_deadzone = 2.0;

    // Workspace Safety
    double max_dist = 0.20; // Max 20cm from home
};

const double DT = 0.008; // 125Hz

// --- HELPERS ---
double apply_deadzone(double val, double limit) {
    if (std::abs(val) < limit) return 0.0;
    return (val > 0) ? (val - limit) : (val + limit);
}

class LowPassFilter {
    Eigen::Vector3d prev = Eigen::Vector3d::Zero();
    double alpha = 0.05; // Very strong filter (0.0 to 1.0)
public:
    Eigen::Vector3d update(const Eigen::Vector3d& in) {
        prev = alpha * in + (1.0 - alpha) * prev;
        return prev;
    }
};

// --- MAIN CONTROLLER ---
int main() {
    std::string ip = "192.168.7.50";
    std::signal(SIGINT, signal_handler);

    try {
        RTDEReceiveInterface rtde_rx(ip);
        RTDEControlInterface rtde_tx(ip);
        Config cfg;
        LowPassFilter lpf_f, lpf_t;

        std::cout << ">>> V12 SERVO STABILIZER (BENCHMARK) <<<" << std::endl;

        // 1. TARE SENSOR
        std::cout << "[INIT] Taring Sensor (2s)... DON'T TOUCH!" << std::endl;
        Eigen::VectorXd bias = Eigen::VectorXd::Zero(6);
        for(int i=0; i<250; ++i) {
            std::vector<double> f = rtde_rx.getActualTCPForce();
            for(int k=0; k<6; ++k) bias(k) += f[k];
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        bias /= 250.0;
        std::cout << "       Bias Z: " << bias(2) << "N" << std::endl;

        // 2. INITIALIZE VIRTUAL MODEL
        std::vector<double> tcp_start = rtde_rx.getActualTCPPose();
        Eigen::Vector3d p_home(tcp_start[0], tcp_start[1], tcp_start[2]);
        Eigen::Vector3d p_virt = p_home;
        Eigen::Vector3d r_fixed(tcp_start[3], tcp_start[4], tcp_start[5]);
        Eigen::Vector3d v_lin = Eigen::Vector3d::Zero();
        
        std::cout << "[READY] Mode: servoL. Push Force > 10N to move." << std::endl;

        // 3. CONTROL LOOP
        while (g_running) {
            auto t_start = std::chrono::steady_clock::now();

            std::vector<double> raw_ft = rtde_rx.getActualTCPForce();
            Eigen::Vector3d F_raw(raw_ft[0]-bias(0), raw_ft[1]-bias(1), raw_ft[2]-bias(2));
            Eigen::Vector3d F_filt = lpf_f.update(F_raw);
            Eigen::Vector3d F_ext;
            for(int i=0; i<3; ++i) F_ext(i) = apply_deadzone(F_filt(i), cfg.force_deadzone);

            Eigen::Vector3d pos_err = p_virt - p_home;
            Eigen::Vector3d acc = (F_ext - cfg.B * v_lin - cfg.K * pos_err) / cfg.M;
            
            v_lin += acc * DT;
            p_virt += v_lin * DT;

            if (F_ext.norm() == 0.0) v_lin *= 0.95; 
            if ((p_virt - p_home).norm() > cfg.max_dist) {
                p_virt = p_home + (p_virt - p_home).normalized() * cfg.max_dist;
                v_lin.setZero();
            }

            std::vector<double> target_pose = {
                p_virt.x(), p_virt.y(), p_virt.z(),
                r_fixed.x(), r_fixed.y(), r_fixed.z()
            };

            rtde_tx.servoL(target_pose, 0.0, 0.0, DT, 0.1, 300);

            static int c = 0;
            if (++c > 60) {
                std::cout << "\rF: " << std::fixed << std::setprecision(1) << F_ext.norm() 
                          << "N | Dist: " << (p_virt - p_home).norm()*1000 << "mm" << std::flush;
                c = 0;
            }
            std::this_thread::sleep_until(t_start + std::chrono::milliseconds(8));
        }

        std::cout << "\nStopping..." << std::endl;
        rtde_tx.servoStop();
        rtde_tx.stopScript();

    } catch (std::exception& e) {
        std::cerr << "ERROR: " << e.what() << std::endl;
    }
    return 0;
}

/*

cd ~/artc_robotics_ws/build
make servo_l_benchmark
./servo_l_benchmark

*/