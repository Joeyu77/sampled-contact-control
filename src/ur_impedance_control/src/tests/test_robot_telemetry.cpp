#include <ur_rtde/rtde_receive_interface.h>
#include <iostream>
#include <vector>
#include <numeric>
#include <thread>
#include <iomanip>
#include <cmath>

/**
 * @brief Phase 1 Test: Telemetry & Connection Stability for UR16e.
 * This version uses direct RTDE calls to avoid RobotState member naming conflicts.
 */
using namespace ur_rtde;

int main() {
    // Robot Configuration
    std::string robot_ip = "192.168.7.10";
    
    std::cout << "=== Phase 1: UR16e Telemetry & Connection Stability Test ===" << std::endl;

    try {
        // 1. Initialize Connection
        RTDEReceiveInterface rtde_rx(robot_ip);
        std::cout << "[SUCCESS] Connected to " << robot_ip << std::endl;

        std::cout << "Starting data collection loop (approx. 5 seconds)..." << std::endl;
        
        std::vector<double> time_intervals;
        auto last_time = std::chrono::steady_clock::now();
        int sample_count = 500; 

        // 2. Data Collection Loop
        for (int i = 0; i < sample_count; ++i) {
            // Read Pose (x, y, z, rx, ry, rz)
            std::vector<double> tcp_pose = rtde_rx.getActualTCPPose();
            // Read Force (fx, fy, fz, tx, ty, tz)
            std::vector<double> tcp_force = rtde_rx.getActualTCPForce();
            
            auto now = std::chrono::steady_clock::now();
            std::chrono::duration<double> elapsed = now - last_time;
            
            if (i > 0) {
                time_intervals.push_back(elapsed.count());
            }
            last_time = now;

            // Print status every 100 frames
            if (i % 100 == 0) {
                std::cout << "Frame [" << std::setw(3) << i << "] "
                          << "| Z-Pos: " << std::fixed << std::setprecision(4) << tcp_pose[2] << " m "
                          << "| Fz: " << std::setw(6) << std::setprecision(2) << tcp_force[2] << " N "
                          << "| Tz: " << std::setw(6) << std::setprecision(2) << tcp_force[5] << " Nm" << std::endl;
            }
            
            // Native UR control runs at 2ms or 8ms. We use 8ms for this stability test.
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }

        // 3. Statistical Analysis
        double sum = std::accumulate(time_intervals.begin(), time_intervals.end(), 0.0);
        double avg_dt = sum / time_intervals.size();
        double freq = 1.0 / avg_dt;

        std::cout << "\n=== Connection Quality Report ===" << std::endl;
        std::cout << "Average Time Step: " << std::fixed << std::setprecision(6) << avg_dt << " s" << std::endl;
        std::cout << "Measured Frequency: " << std::setprecision(2) << freq << " Hz" << std::endl;

        // 4. Verification Logic
        if (freq > 110.0 && freq < 140.0) {
            std::cout << "[PASS] Telemetry is stable at ~125Hz." << std::endl;
        } else {
            std::cout << "[WARNING] Unstable frequency detected. Check network." << std::endl;
        }

    } catch (std::exception& e) {
        std::cerr << "[FAIL] Could not connect to robot: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}