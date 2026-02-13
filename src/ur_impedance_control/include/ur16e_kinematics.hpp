#ifndef UR16E_KINEMATICS_HPP
#define UR16E_KINEMATICS_HPP

#include <vector>
#include <cmath>
#include <Eigen/Dense>

class UR16eKinematics {
public:
    // UR16e DH Parameters (e-Series)
    // Source: Universal Robots Support Site
    const double d[6] = {0.1807, 0.0, 0.0, 0.17415, 0.11985, 0.11655};
    const double a[6] = {0.0, -0.4784, -0.360, 0.0, 0.0, 0.0};
    const double alpha[6] = {M_PI/2, 0.0, 0.0, M_PI/2, -M_PI/2, 0.0};

    // Calculate Forward Kinematics for each joint (needed for Jacobian)
    // Returns transformation matrices T_0_1, T_0_2, ... T_0_6
    void getTransforms(const std::vector<double>& q, std::vector<Eigen::Matrix4d>& T_res) {
        T_res.resize(6);
        Eigen::Matrix4d T_prev = Eigen::Matrix4d::Identity();

        for (int i = 0; i < 6; ++i) {
            Eigen::Matrix4d T_i;
            double ct = cos(q[i]);
            double st = sin(q[i]);
            double ca = cos(alpha[i]);
            double sa = sin(alpha[i]);

            T_i << ct, -st*ca,  st*sa,  a[i]*ct,
                   st,  ct*ca, -ct*sa,  a[i]*st,
                   0,   sa,     ca,     d[i],
                   0,   0,      0,      1;

            T_prev = T_prev * T_i;
            T_res[i] = T_prev;
        }
    }

    // Analytic Jacobian Solver
    // J = [J_pos; J_rot] (6x6 matrix)
    void getJacobian(const std::vector<double>& q, Eigen::MatrixXd& J) {
        J = Eigen::MatrixXd::Zero(6, 6);
        std::vector<Eigen::Matrix4d> T;
        getTransforms(q, T);

        // Z-axis vectors for each frame (z_0 to z_5)
        std::vector<Eigen::Vector3d> z(6);
        // Position vectors for each frame origin (p_0 to p_5)
        std::vector<Eigen::Vector3d> p(6);

        // Frame 0 (Base)
        Eigen::Vector3d z_0(0, 0, 1);
        Eigen::Vector3d p_0(0, 0, 0);

        // Extract z and p from Transformation Matrices
        for(int i=0; i<6; ++i) {
            z[i] = T[i].block<3,1>(0,2);
            p[i] = T[i].block<3,1>(0,3);
        }

        // End-effector position (p_6) is p[5] in this indexing because T[5] is T_0_6
        Eigen::Vector3d p_e = p[5];

        // Fill Jacobian Columns
        // Column 0 (Base Joint)
        J.block<3,1>(0,0) = z_0.cross(p_e - p_0); // J_pos
        J.block<3,1>(3,0) = z_0;                  // J_rot

        // Columns 1-5
        for(int i=1; i<6; ++i) {
            // J_pos = z_{i-1} x (p_e - p_{i-1})
            // J_rot = z_{i-1}
            J.block<3,1>(0,i) = z[i-1].cross(p_e - p[i-1]);
            J.block<3,1>(3,i) = z[i-1];
        }
    }
};

#endif // UR16E_KINEMATICS_HPP