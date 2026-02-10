#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class FramesMath {
public:
    static Eigen::Matrix<double, 6, 1> computePoseError(
        const Eigen::Vector3d& p_curr, const Eigen::Quaterniond& q_curr,
        const Eigen::Vector3d& p_target, const Eigen::Quaterniond& q_target) 
    {
        Eigen::Matrix<double, 6, 1> error;
        
        // 1. Translation Error
        error.head<3>() = p_target - p_curr; 

        // 2. Rotation Error (with Shortest Path check)
        Eigen::Quaterniond q_c = q_curr;
        Eigen::Quaterniond q_d = q_target;

        // [CRITICAL] Check for Double Cover
        // If dot product is negative, q and -q represent same rotation but far apart in vector space.
        // Flip one to ensure shortest path interpolation.
        if (q_c.coeffs().dot(q_d.coeffs()) < 0.0) {
            q_c.coeffs() *= -1.0; 
        }

        // q_err = q_target * q_curr_inverse
        Eigen::Quaterniond q_err = q_d * q_c.inverse();
        
        // Convert to Axis-Angle
        Eigen::AngleAxisd aa(q_err);
        double angle = aa.angle();
        Eigen::Vector3d axis = aa.axis();

        // Wrap to [-pi, pi]
        if (angle > M_PI) angle -= 2.0 * M_PI;
        if (angle < -M_PI) angle += 2.0 * M_PI;

        error.tail<3>() = axis * angle;

        return error;
    }
};