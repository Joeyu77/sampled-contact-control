#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>
#include <vector>
#include <cmath>

/**
 * @brief Represents the internal state of the UR3 robot.
 * All spatial data is expressed relative to the Robot Base Frame.
 */
struct RobotState {
    Eigen::Vector3d tcp_pos;       // Translation [x, y, z] in meters
    Eigen::Quaterniond tcp_quat;   // Rotation expressed as Unit Quaternion [w, x, y, z]
    Eigen::Matrix<double, 6, 1> q; // Joint positions in radians
    Eigen::Matrix<double, 6, 1> dq;// Joint velocities in rad/s
    double timestamp;              // Robot controller timestamp
    
    RobotState() {
        tcp_pos.setZero();
        tcp_quat.setIdentity();
        q.setZero();
        dq.setZero();
        timestamp = 0.0;
    }

    /**
     * @brief Converts UR Pose vector [x, y, z, rx, ry, rz] to internal state.
     * UR uses Rotation Vector (Axis-Angle) for orientation.
     */
    void setTcpPoseFromUR(const std::vector<double>& pose_vec) {
        if (pose_vec.size() < 6) return;
        
        // 1. Set position
        tcp_pos << pose_vec[0], pose_vec[1], pose_vec[2];

        // 2. Convert Rotation Vector (rx, ry, rz) to Quaternion
        Eigen::Vector3d rot_vec(pose_vec[3], pose_vec[4], pose_vec[5]);
        double angle = rot_vec.norm();
        
        if (angle < 1e-6) {
            tcp_quat.setIdentity();
        } else {
            Eigen::Vector3d axis = rot_vec.normalized();
            tcp_quat = Eigen::AngleAxisd(angle, axis);
        }
        tcp_quat.normalize(); 
    }
};