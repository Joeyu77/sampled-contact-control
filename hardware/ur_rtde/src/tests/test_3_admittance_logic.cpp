#include <ur_rtde/rtde_receive_interface.h>
#include <iostream>
#include <vector>
#include <iomanip>
#include <cmath>

/**
 * @brief Phase 3: Admittance Directional Logic Check (UR16e).
 * Analyzes Force input and calculates the intended Admittance velocity.
 * NO MOVEMENT - Used to verify that +/- directions match the world frame.
 */
using namespace ur_rtde;

int main() {
    std::string robot_ip = "192.168.7.10";
    
    // Validated constants from Phase 2
    const double DEADZONE_F = 2.0;    // Newtons
    const double B_DAMPING = 400.0;   // Damping coefficient (Ns/m)
    
    try {
        RTDEReceiveInterface rtde_rx(robot_ip);
        std::cout << "=== Phase 3: Admittance Logic & Directional Check ===" << std::endl;
        std::cout << "Config: Deadzone = " << DEADZONE_F << "N | B = " << B_DAMPING << std::endl;
        std::cout << "[INFO] Please push the robot in different axes to verify directions.\n" << std::endl;

        std::cout << "  Axis  |  Force(N)  |  Target Vel(m/s)  |  Direction" << std::endl;
        std::cout << "-------------------------------------------------------" << std::endl;

        while (true) {
            std::vector<double> ft = rtde_rx.getActualTCPForce();
            double target_v[3] = {0, 0, 0};

            // Admittance Math: v = (F - deadzone) / B
            for (int i = 0; i < 3; ++i) {
                if (std::abs(ft[i]) > DEADZONE_F) {
                    target_v[i] = (ft[i] > 0 ? ft[i] - DEADZONE_F : ft[i] + DEADZONE_F) / B_DAMPING;
                }
            }

            // Real-time multi-axis display
            std::cout << "\r" << std::fixed << std::setprecision(3)
                      << "  X: " << std::setw(6) << ft[0] << " | v: " << std::setw(6) << target_v[0] << " | "
                      << (target_v[0] != 0 ? (target_v[0] > 0 ? "[+X]" : "[-X]") : " -- ")
                      << "  Y: " << std::setw(6) << ft[1] << " | v: " << std::setw(6) << target_v[1] << " | "
                      << (target_v[1] != 0 ? (target_v[1] > 0 ? "[+Y]" : "[-Y]") : " -- ")
                      << "  Z: " << std::setw(6) << ft[2] << " | v: " << std::setw(6) << target_v[2] << " | "
                      << (target_v[2] != 0 ? (target_v[2] > 0 ? "[+Z]" : "[-Z]") : " -- ")
                      << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    } catch (std::exception& e) {
        std::cerr << "Connection Error: " << e.what() << std::endl;
    }
    return 0;
}