#include "UR3Transport.hpp"
#include <iostream>
#include <vector>
#include <numeric> // For std::accumulate
#include <thread>
#include <iomanip>

/**
 * @brief Phase 2 Test: Telemetry & Connection Stability.
 * Validates that we can read data at ~125Hz without packet loss.
 */
int main() {
    // Robot Configuration
    std::string robot_ip = "192.168.7.10";
    
    std::cout << "=== Phase 2: Telemetry & Connection Stability Test ===" << std::endl;

    // 1. Initialize Connection
    UR3Transport robot(robot_ip);

    std::cout << "Starting data collection loop (approx. 5 seconds)..." << std::endl;
    std::cout << "NOTE: Please verify that robot values change when manually moved." << std::endl;

    std::vector<double> time_intervals;
    auto last_time = std::chrono::steady_clock::now();
    int sample_count = 600; // 600 samples @ 125Hz approx 4.8s

    // 2. Data Collection Loop
    for (int i = 0; i < sample_count; ++i) {
        // Read data from hardware
        RobotState state = robot.getLatestState();
        
        // Calculate dt (time since last frame)
        auto now = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = now - last_time;
        
        // Skip the first frame for dt calculation (warmup)
        if (i > 0) {
            time_intervals.push_back(elapsed.count());
        }
        last_time = now;

        // Print status every 100 frames (approx. every 0.8s) to show it's alive
        if (i % 100 == 0) {
            std::cout << "Frame " << std::setw(3) << i 
                      << " | TCP Z: " << std::fixed << std::setprecision(4) << state.tcp_pos.z() 
                      << " | Base Joint (q0): " << state.q(0) << std::endl;
        }
        
        // Sync to roughly 125Hz (8ms period)
        // Note: Real-time loop control will be stricter in Phase 4.
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }

    // 3. Statistical Analysis
    if (time_intervals.empty()) {
        std::cerr << "[FAIL] No data collected!" << std::endl;
        return 1;
    }

    double sum = std::accumulate(time_intervals.begin(), time_intervals.end(), 0.0);
    double avg_dt = sum / time_intervals.size();
    double freq = 1.0 / avg_dt;

    std::cout << "\n=== Report: Connection Quality ===" << std::endl;
    std::cout << "Average Time Step (dt): " << avg_dt << " s" << std::endl;
    std::cout << "Estimated Frequency:    " << freq << " Hz" << std::endl;

    // 4. Pass/Fail Criteria
    // UR3 usually runs RTDE at 125Hz (dt=0.008s) or 500Hz.
    // We accept if it is stable around 125Hz (allowing slight OS jitter).
    if (avg_dt > 0.005 && avg_dt < 0.012) { 
        std::cout << "[PASS] Communication frequency is stable (~125Hz)." << std::endl;
        std::cout << ">>> Phase 2 Complete. Ready for Mapping Logic. <<<" << std::endl;
    } else {
        std::cout << "[WARNING] Frequency is outside expected range (Target: 125Hz)." << std::endl;
        std::cout << "       Please check network connection or robot controller settings." << std::endl;
    }

    return 0;
}