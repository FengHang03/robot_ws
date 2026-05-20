# pragma once

# include "robot_model.hpp"

# include <Eigen/Dense>

# include <vector>

struct IKResult
{
    bool success;
    int iterations;
    double final_error;
    std::vector<double> q_solution;
    double max_dq_norm;
    double min_condition;
    double max_condition;
};

struct JointLimit
{
    double min_position;
    double max_position;
};

struct IKOptions
{
    int max_iterations = 200;
    double tolerance = 1e-4;
    double step_size = 0.5;
    double lambda = 0.01;
    double max_delta_q = 0.05;

    bool use_damped_least_squares = true;
    bool use_joint_limits = false;
    bool verbose = true;

    double orientation_tolerance = 1e-3;
    double orientation_weight = 0.5;

    std::vector<JointLimit> joint_limits;
};

struct PoseIKResult {
    bool success;
    int iterations;
    double final_position_error;
    double final_orientation_error;
    std::vector<double> q_solution;
    double max_dq_norm;
    double min_condition;
    double max_condition;
};

Eigen::Vector3d computeOrientationError(
    const Eigen::Matrix3d& R_current,
    const Eigen::Matrix3d& R_target
);

PoseIKResult solvePoseIK(
    const RobotModel& robot,
    const std::vector<double>& q_initial,
    const Eigen::Matrix4d& target_pose,
    const IKOptions& options
);

Eigen::MatrixXd pseudoInverse(
    const Eigen::MatrixXd& J,
    double tolerance = 1e-6
);

Eigen::VectorXd dampedLeastSquares(
    const Eigen::MatrixXd& J,
    const Eigen::VectorXd& error,
    double lambda
);

void clampVector(
    Eigen::VectorXd& v,
    double max_abs_value
);

void clampJointLimits(
    std::vector<double>& q,
    const std::vector<JointLimit>& joint_limits
);

double computeConditionNumber(
    const Eigen::MatrixXd& J
);

IKResult solvePositionIK(
    const RobotModel& robot,
    const std::vector<double>& q_initial,
    const Eigen::Vector3d& target_position,
    const IKOptions& options
);
