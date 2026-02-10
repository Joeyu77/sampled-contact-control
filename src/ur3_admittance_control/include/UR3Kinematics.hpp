#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <iostream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/**
 * @brief Kinematics library for Universal Robots UR3.
 * Calculates Geometric Jacobian locally without querying the controller.
 */
class UR3Kinematics {
public:
    /**
     * @brief Computes the Geometric Jacobian matrix (6x6) relative to the Base Frame.
     * @param q_vec Joint positions std::vector (must be size 6).
     * @return 6x6 Jacobian Matrix.
     */
    static Eigen::MatrixXd getJacobian(const std::vector<double>& q_vec) {
        if (q_vec.size() != 6) {
            std::cerr << "[ERROR] UR3Kinematics: Invalid joint vector size." << std::endl;
            return Eigen::MatrixXd::Identity(6, 6);
        }

        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, 6);
        
        // UR3 Standard DH Parameters
        // a: Link length (meters)
        // d: Link offset (meters)
        // alpha: Link twist (radians)
        const double d[] = {0.1519, 0.0, 0.0, 0.11235, 0.08535, 0.0819};
        const double a[] = {0.0, -0.24365, -0.21325, 0.0, 0.0, 0.0};
        const double alpha[] = {M_PI/2.0, 0.0, 0.0, M_PI/2.0, -M_PI/2.0, 0.0};

        // Transformation Matrix Accumulator
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        
        // Vectors to store z-axis and origin of each frame
        // z_0 is UnitZ, p_0 is Zero
        std::vector<Eigen::Vector3d> z_axes;
        std::vector<Eigen::Vector3d> p_origins;
        z_axes.push_back(Eigen::Vector3d::UnitZ());
        p_origins.push_back(Eigen::Vector3d::Zero());

        // 1. Forward Kinematics to find all frame origins and z-axes
        for(int i=0; i<6; ++i) {
            Eigen::Matrix4d Ti = Eigen::Matrix4d::Identity();
            double c = cos(q_vec[i]);
            double s = sin(q_vec[i]);
            double ca = cos(alpha[i]);
            double sa = sin(alpha[i]);

            // Standard DH Transformation Matrix
            Ti << c, -s*ca, s*sa, a[i]*c,
                  s, c*ca, -c*sa, a[i]*s,
                  0, sa,    ca,   d[i],
                  0, 0,     0,    1;
            
            T = T * Ti;
            
            // Extract Z-axis (first 3 rows of 3rd column)
            z_axes.push_back(T.block<3,1>(0,2)); 
            // Extract Origin (first 3 rows of 4th column)
            p_origins.push_back(T.block<3,1>(0,3)); 
        }

        // End-Effector Position (p_6)
        Eigen::Vector3d p_e = p_origins.back();

        // 2. Assemble Jacobian
        // J_i = [ z_{i-1} x (p_e - p_{i-1}) ]  <-- Linear Velocity Part
        //       [ z_{i-1}                   ]  <-- Angular Velocity Part
        for(int i=0; i<6; ++i) {
            Eigen::Vector3d z_prev = z_axes[i];
            Eigen::Vector3d p_prev = p_origins[i];
            
            // Linear part (Cross Product)
            J.block<3,1>(0,i) = z_prev.cross(p_e - p_prev);
            
            // Angular part (Axis of rotation)
            J.block<3,1>(3,i) = z_prev;
        }

        return J;
    }
};