#pragma once

#include <ur_rtde/rtde_receive_interface.h>
#include <ur_rtde/rtde_control_interface.h>
#include "RobotState.hpp"
#include <memory>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

/**
 * @brief Handles low-level communication with the Universal Robots controller via RTDE.
 * Acts as the hardware abstraction layer.
 */
class UR3Transport {
public:
    /**
     * @brief Constructor: Establishes connection to the robot.
     * @param ip The IP address of the UR robot (e.g., "192.168.7.10").
     */
    UR3Transport(std::string ip) : ip_(ip) {
        try {
            std::cout << "[INFO] Connecting to robot at " << ip_ << "..." << std::endl;
            
            // Initialize RTDE interfaces
            // receive_interface: reads state (q, dq, tcp)
            // control_interface: sends commands (speedJ, servoJ) - not used in Phase 2
            rtde_receive_ = std::make_unique<ur_rtde::RTDEReceiveInterface>(ip_);
            rtde_control_ = std::make_unique<ur_rtde::RTDEControlInterface>(ip_);
            
            std::cout << "[INFO] Connection established successfully." << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "[FATAL] Connection failed: " << e.what() << std::endl;
            std::cerr << "       Is the robot powered on? Is the Ethernet cable connected?" << std::endl;
            exit(1);
        }
    }

    /**
     * @brief Reads the latest data from the robot and populates RobotState.
     * @return RobotState struct containing current pose, q, dq, etc.
     */
    RobotState getLatestState() {
        RobotState state;
        
        // 1. Get TCP Pose [x, y, z, rx, ry, rz]
        // Note: UR returns Rotation Vector (Axis-Angle). 
        // RobotState::setTcpPoseFromUR handles the conversion to Quaternion internally.
        std::vector<double> actual_tcp_pose = rtde_receive_->getActualTCPPose();
        state.setTcpPoseFromUR(actual_tcp_pose);

        // 2. Get Joint Positions (q) and Velocities (dq)
        std::vector<double> q = rtde_receive_->getActualQ();
        std::vector<double> dq = rtde_receive_->getActualQd(); 
        
        // Map std::vector to Eigen
        for(int i=0; i<6; ++i) {
            state.q(i) = q[i];
            state.dq(i) = dq[i];
        }

        // 3. Get Timestamp (Robot controller time)
        state.timestamp = rtde_receive_->getTimestamp();
        
        return state;
    }

private:
    std::string ip_;
    // Unique pointers manage the memory of the RTDE interfaces automatically
    std::unique_ptr<ur_rtde::RTDEReceiveInterface> rtde_receive_;
    std::unique_ptr<ur_rtde::RTDEControlInterface> rtde_control_;
};