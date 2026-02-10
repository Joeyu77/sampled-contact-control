#pragma once
#include <Eigen/Dense>
#include <iostream>
#include <vector>

/**
 * @brief Handles the mapping between Cartesian Space (Task Space) and Joint Space.
 */
class TaskJointMapping {
public:
    /**
     * @brief Computes joint velocities q_dot given a desired Cartesian twist.
     * Uses Damped Least Squares (DLS) to handle singularities.
     * @param J The 6x6 Geometric Jacobian matrix from the robot.
     * @param twist Desired 6D velocity [vx, vy, vz, wx, wy, wz].
     * @param lambda Damping factor for SVD (prevents velocity explosion near singularities).
     * @return 6x1 vector of joint velocities.
     */
    static Eigen::VectorXd mapTwistToJointVel(const Eigen::MatrixXd& J, 
                                              const Eigen::VectorXd& twist, 
                                              double lambda = 0.01) 
    {
        // Formula: q_dot = J^T * (J * J^T + lambda^2 * I)^-1 * twist
        Eigen::MatrixXd JJT = J * J.transpose();
        Eigen::MatrixXd I = Eigen::MatrixXd::Identity(6, 6);
        
        // Solve for joint velocities
        Eigen::VectorXd q_dot = J.transpose() * (JJT + lambda * lambda * I).inverse() * twist;
        
        return q_dot;
    }
};