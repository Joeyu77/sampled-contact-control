#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include <iostream>
#include <thread>
#include <vector>
#include <iomanip>
#include <cmath>
#include <algorithm>

/**
 * @brief Phase 2: Sensor Zeroing & Noise Floor Analysis.
 * Purpose: Verify that zeroFtSensor() effectively removes payload weight
 * and determine the minimum deadzone required for stable impedance control.
 */
using namespace ur_rtde;

int main() {
    std::string robot_ip = "192.168.7.10";

    try {
        RTDEReceiveInterface rtde_rx(robot_ip);
        RTDEControlInterface rtde_tx(robot_ip);

        std::cout << "=== Phase 2: Sensor Zeroing & Noise Analysis (UR16e) ===" << std::endl;
        
        // Step 1: Execute Tare (Zeroing)
        // Ensure the robot is NOT moving and NOT in contact with anything.
        std::cout << "[ACTION] Zeroing sensor... Please keep the environment quiet." << std::endl;
        rtde_tx.zeroFtSensor(); 
        std::this_thread::sleep_for(std::chrono::seconds(3)); // Give it time to settle
        std::cout << "[SUCCESS] Sensor Tare complete." << std::endl;

        // Data containers for noise analysis
        std::vector<double> fz_samples;
        double max_fz = -999.0, min_fz = 999.0;

        std::cout << "\nAnalyzing Static Noise (5 seconds)..." << std::endl;
        std::cout << "Fx(N)   Fy(N)   Fz(N)  |  Tx(Nm)  Ty(Nm)  Tz(Nm)" << std::endl;
        std::cout << "----------------------------------------------------" << std::endl;

        for (int i = 0; i < 100; ++i) {
            std::vector<double> ft = rtde_rx.getActualTCPForce();
            
            // Track Fz fluctuations for deadzone advice
            fz_samples.push_back(ft[2]);
            max_fz = std::max(max_fz, ft[2]);
            min_fz = std::min(min_fz, ft[2]);

            // Print real-time raw data after zeroing
            std::cout << "\r" << std::fixed << std::setprecision(3)
                      << std::setw(6) << ft[0] << "  "
                      << std::setw(6) << ft[1] << "  "
                      << std::setw(6) << ft[2] << "  |  "
                      << std::setw(7) << ft[3] << "  "
                      << std::setw(7) << ft[4] << "  "
                      << std::setw(7) << ft[5] << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        // Final Noise Report
        double p2p_noise = std::abs(max_fz - min_fz);
        std::cout << "\n\n=== Noise Analysis Report ===" << std::endl;
        std::cout << "Peak-to-Peak Fz Noise: " << p2p_noise << " N" << std::endl;
        std::cout << "Recommended Deadzone:  " << std::max(2.0, p2p_noise * 2.0) << " N" << std::endl;
        
        if (std::abs(max_fz) < 1.0) {
            std::cout << "[RESULT] Zeroing successful. Force is near absolute zero." << std::endl;
        } else {
            std::cout << "[WARNING] Offset detected. Check if payload is correctly defined in UR Pendant." << std::endl;
        }

    } catch (std::exception& e) {
        std::cerr << "[FAIL] Error: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}