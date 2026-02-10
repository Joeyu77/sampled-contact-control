/**
 * ================================================================================================
 * TEST: ZERO LOAD SENSOR DRIFT RECORDER
 * * OBJECTIVE: Record raw force data without any control commands.
 * * DURATION: Runs until Ctrl+C (Record at least 30-60 seconds).
 * * OUTPUT: Saves data to 'sensor_drift_data.csv'.
 * * PRE-REQUISITE: 
 * 1. Go to UR Tablet -> Installation -> Payload.
 * 2. Set Payload to 0.0 kg (and remove any tools from the robot flange).
 * 3. Make sure the robot is STATIONARY.
 * ================================================================================================
 */

#include <ur_rtde/rtde_receive_interface.h>
#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>
#include <iomanip>

using namespace ur_rtde;

std::atomic<bool> g_running(true);
void signal_handler(int signum) {
    g_running = false;
}

int main() {
    // 1. Setup
    std::string ip = "192.168.7.50";
    std::signal(SIGINT, signal_handler);
    
    std::cout << ">>> CONNECTING TO UR3 FOR PASSIVE MONITORING..." << std::endl;
    try {
        RTDEReceiveInterface rtde_rx(ip);
        
        // Open CSV file
        std::ofstream csv_file("sensor_drift_data.csv");
        csv_file << "Time,Fx,Fy,Fz,Tx,Ty,Tz,F_Mag\n"; // Header

        std::cout << ">>> CONNECTED. RECORDING DATA..." << std::endl;
        std::cout << ">>> PLEASE DO NOT TOUCH THE ROBOT." << std::endl;
        std::cout << ">>> Press Ctrl+C to stop recording.\n" << std::endl;

        auto start_time = std::chrono::steady_clock::now();
        
        // Statistics
        double max_drift = 0.0;
        double min_val = 999.0;
        
        // Initial Reference (Take first reading as zero point for display comparison)
        std::vector<double> init_ft = rtde_rx.getActualTCPForce();

        while (g_running) {
            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double>(now - start_time).count();

            // 2. Get Data (Raw Force)
            std::vector<double> ft = rtde_rx.getActualTCPForce();
            
            // Calculate Magnitude
            double f_mag = std::sqrt(ft[0]*ft[0] + ft[1]*ft[1] + ft[2]*ft[2]);
            
            // Update Stats
            if (f_mag > max_drift) max_drift = f_mag;
            if (f_mag < min_val) min_val = f_mag;

            // 3. Save to File
            csv_file << elapsed << "," 
                     << ft[0] << "," << ft[1] << "," << ft[2] << ","
                     << ft[3] << "," << ft[4] << "," << ft[5] << ","
                     << f_mag << "\n";

            // 4. Print Live Status (every 100ms)
            static int counter = 0;
            if (++counter > 10) {
                std::cout << "\r[REC] Time: " << std::fixed << std::setprecision(1) << elapsed << "s"
                          << " | F_Mag: " << std::setprecision(3) << f_mag << "N"
                          << " | Max Drift: " << max_drift << "N"
                          << " | Raw Z: " << ft[2] << "N   " << std::flush;
                counter = 0;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 100Hz Sampling
        }

        csv_file.close();
        std::cout << "\n\n>>> DATA SAVED to 'sensor_drift_data.csv'." << std::endl;
        std::cout << ">>> Use the Python script to plot this file." << std::endl;

    } catch (std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
    }

    return 0;
}


/*

cd ~/artc_robotics_ws/build
cmake ../src/ur3_admittance_control
make test_sensor_drift
./test_sensor_drift

python3 plot_drift.py

*/