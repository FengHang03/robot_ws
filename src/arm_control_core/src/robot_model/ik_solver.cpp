# include "ik_solver.hpp"

# include <Eigen/Dense>

# include <iostream>
# include <vector>
# include <algorithm>
# include <cmath>
# include <limits>
# include <stdexcept>

Eigen::MatrixXd pseudoInverse(
    const Eigen::MatrixXd& J,
    double tolerance
) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(
        J, 
        Eigen::ComputeThinU | Eigen::ComputeThinV
    );

    const Eigen::VectorXd singular_values = 
        svd.singularValues();

    double singular_value_max = singular_values.maxCoeff();

    const double adaptive_tolerance =
    std::max(
        tolerance,
        static_cast<double>(std::max(J.rows(), J.cols()))
        * std::numeric_limits<double>::epsilon()
        * singular_value_max
    );

    Eigen::VectorXd singular_values_inv = 
        Eigen::VectorXd::Zero(singular_values.size());

    for (int i = 0; i < singular_values_inv.size(); ++i) {
        if (singular_values(i) > adaptive_tolerance) {
            singular_values_inv(i) = 1.0 / singular_values(i);
        }
    }

    return svd.matrixV()
        * singular_values_inv.asDiagonal() 
        * svd.matrixU().transpose();
}

double adaptiveLambda(
    const Eigen::MatrixXd& J,
    double lambda_min = 0.005,
    double lambda_max = 0.1,
    double k = 50.0)
{
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
    const Eigen::VectorXd singular_values = svd.singularValues();

    const double sigma_min =
        singular_values(singular_values.size() - 1);

    double lambda =
        lambda_min + (lambda_max - lambda_min) * std::exp(-k * sigma_min);

    return std::clamp(lambda, lambda_min, lambda_max);
}

Eigen::VectorXd dampedLeastSquares(
    const Eigen::MatrixXd& J,
    const Eigen::VectorXd& error,
    double lambda
) {
    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(J.rows(), J.rows());

    return J.transpose()
        * (J * J.transpose() + lambda * lambda * I).ldlt().solve(error);
}

double adaptiveLambdaFromSigmaMin(
    const Eigen::MatrixXd& J,
    double lambda_min,
    double lambda_max,
    double k)
{
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);

    const Eigen::VectorXd singular_values =
        svd.singularValues();

    if (singular_values.size() == 0)
    {
        throw std::runtime_error(
            "adaptiveLambdaFromSigmaMin failed: empty singular values");
    }

    const double sigma_min =
        singular_values(singular_values.size() - 1);

    const double lambda =
        lambda_min
        + (lambda_max - lambda_min) * std::exp(-k * sigma_min);

    return std::clamp(lambda, lambda_min, lambda_max);
}

void clampVector(
    Eigen::VectorXd& v,
    double max_abs_value
) {
    for (int i = 0; i < v.size(); ++i) {
        v(i) = std::clamp(
            v(i),
            -max_abs_value,
            max_abs_value
        );
    }
}

void clampJointLimits(
    std::vector<double>& q,
    const std::vector<JointLimit>& joint_limits
) {
    if (q.size() != joint_limits.size()) {
        throw std::runtime_error(
            "clampJointLimits failed: q size does not match joint limits size"
        );
    }
    for (std::size_t i = 0; i < q.size(); ++i) {
        q[i] = std::clamp(
            q[i],
            joint_limits[i].min_position,
            joint_limits[i].max_position
        );
    }
}

double computeConditionNumber(
    const Eigen::MatrixXd& J
) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);

    const Eigen::VectorXd singular_values = svd.singularValues();

    if (singular_values.size() == 0) {
        throw std::runtime_error(
            "computeConditionNumber failed: empty singular values."
        );
    }

    const double sigma_max = singular_values(0);
    const double sigma_min = singular_values(singular_values.size() - 1);

    const double eps = 1e-8;

    return sigma_max / std::max(sigma_min, eps);
}

IKResult solvePositionIK(
    const RobotModel& robot,
    const std::vector<double>& q_initial,
    const Eigen::Vector3d& target_position,
    const IKOptions& options
) {
    if (q_initial.size() != robot.dof())
    {
        throw std::runtime_error(
            "solvePositionIK failed: q_initial size does not match robot DOF");
    }

    std::vector<double> q = q_initial;
    double max_dq_norm = 0;

    double min_cond = std::numeric_limits<double>::max();
    double max_cond = 0.0;
    bool cond_computed = false; // 处理初始已收敛的边界情况

    for (int iter = 0; iter < options.max_iterations; ++iter) {
        const Eigen::Vector3d current_position = 
            robot.endEffectorPosition(q);

        const Eigen::Vector3d error = target_position - current_position;

        const double error_norm = error.norm();

        if (error_norm < options.tolerance) {
            if (!cond_computed) {
                min_cond = max_cond = std::numeric_limits<double>::quiet_NaN();
            }
            return {
                true,
                iter,
                error_norm,
                q,
                max_dq_norm,
                min_cond,
                max_cond,
            };
        }

        const Eigen::MatrixXd J = robot.geometricJacobian(q);
        const Eigen::MatrixXd Jv = J.block(0, 0, 3, robot.dof());
        Eigen::VectorXd dq;

        if (options.use_damped_least_squares) {
            dq = dampedLeastSquares(Jv, 
                    error,
                    options.lambda);
        } else {
            dq = pseudoInverse(Jv) * error;
        }
        
        dq = options.step_size * dq;

        clampVector(
            dq,
            options.max_delta_q
        );

        max_dq_norm = std::max(dq.norm(), max_dq_norm);

        const double condition_number = 
                computeConditionNumber(Jv);

        cond_computed = true;
        
        min_cond = std::min(min_cond, condition_number);
        max_cond = std::max(max_cond, condition_number);

        if (options.verbose) {

            const double condition_number = 
                computeConditionNumber(Jv);

            std::cout << "iter " << iter
                      << " error: " << error_norm
                      << " dq_norm: " << dq.norm()
                      << " condition: " << condition_number
                      << "\n";
        }

        for (std::size_t i = 0; i < q.size(); ++i) {
            q[i] += dq(static_cast<int>(i));
        }

        if (options.use_joint_limits) {
            clampJointLimits(q, options.joint_limits);
        }
    }

    const Eigen::Vector3d final_position = 
        robot.endEffectorPosition(q);

    const double final_error = 
        (target_position - final_position).norm();

    return {
        false,
        options.max_iterations,
        final_error,
        q,
        max_dq_norm,
        min_cond,
        max_cond
    };
}

Eigen::Vector3d computeOrientationError(
    const Eigen::Matrix3d& R_current,
    const Eigen::Matrix3d& R_target
) {
    const Eigen::Matrix3d R_error = R_target * R_current.transpose();
    const Eigen::AngleAxisd aa(R_error);
    const double angle = aa.angle();

    if (std::abs(angle) < 1e-12) {
        return Eigen::Vector3d::Zero();
    }
    return angle * aa.axis();
}

PoseIKResult solvePoseIK(
    const RobotModel& robot,
    const std::vector<double>& q_initial,
    const Eigen::Matrix4d& target_pose,
    const IKOptions& options
) {
    // 1. check q_initial.size()
    if (q_initial.size() != robot.dof())
    {
        throw std::runtime_error(
            "solvePoseIK failed: q_initial size does not match robot DOF");
    }

    // 2. extract target_position and target_rotation
    Eigen::Vector3d target_position =
        target_pose.block<3,1>(0,3);

    Eigen::Matrix3d target_rotation =
        target_pose.block<3,3>(0,0);

    // 3. assignment the q
    std::vector<double> q = q_initial;

    // 4. initlization
    double max_dq_norm = 0;
    double min_condition = std::numeric_limits<double>::max();;
    double max_condition = 0;
    bool cond_computed = false;

    // 5. calculation
    for (int iter = 0; iter < options.max_iterations; ++iter) {
        Eigen::Matrix4d current_pose = robot.forwardKinematics(q);

        Eigen::Vector3d current_position = 
            current_pose.block<3, 1>(0, 3);
        Eigen::Matrix3d current_orientation = 
            current_pose.block<3, 3>(0, 0);

        Eigen::Vector3d position_error = target_position - current_position;
        Eigen::Vector3d orientation_error = computeOrientationError(current_orientation, target_rotation);

        Eigen::VectorXd error(6);
        error.head<3>() = position_error;
        error.tail<3>() = options.orientation_weight * orientation_error;

        double position_error_norm = position_error.norm();
        double orientation_error_norm = orientation_error.norm();

        if (position_error_norm < options.tolerance && 
            orientation_error_norm < options.orientation_tolerance) {
            if (!cond_computed) {
                min_condition = max_condition = std::numeric_limits<double>::quiet_NaN();
            }
            return {
                true,
                iter,
                position_error.norm(),
                orientation_error.norm(),
                q,
                max_dq_norm,
                min_condition,
                max_condition
            };
        }

        const Eigen::MatrixXd J = robot.geometricJacobian(q);

        Eigen::VectorXd dq;
        if (options.use_damped_least_squares) {
            dq = dampedLeastSquares(J, error, options.lambda);
        } else {
            dq = pseudoInverse(J, options.tolerance) * error;
        }

        dq = options.step_size * dq;

        clampVector(dq, options.max_delta_q);

        max_dq_norm = std::max(dq.norm(), max_dq_norm);

        const double condition_number = 
                computeConditionNumber(J);

        cond_computed = true;
        
        min_condition = std::min(min_condition, condition_number);
        max_condition = std::max(max_condition, condition_number);

        if (options.verbose) {

            std::cout << "iter " << iter
                      << " position error: " << position_error_norm
                      << " orientation error: " << orientation_error_norm
                      << " dq_norm: " << dq.norm()
                      << " condition: " << condition_number
                      << "\n";
        }

        for (std::size_t i = 0; i < q.size(); ++i) {
            q[i] += dq(static_cast<int>(i));
        }

        if (options.use_joint_limits) {
            clampJointLimits(q, options.joint_limits);
        }
    }

    Eigen::Matrix4d final_pose = robot.forwardKinematics(q);
    Eigen::Vector3d final_position =
        final_pose.block<3,1>(0,3);
    Eigen::Matrix3d final_rotation = 
        final_pose.block<3,3>(0,0);

    double final_position_error = (target_position - final_position).norm();
    double final_rotation_error = computeOrientationError(final_rotation, target_rotation).norm();

    return {
        false,
        options.max_iterations,
        final_position_error,
        final_rotation_error,
        q,
        max_dq_norm,
        min_condition,
        max_condition
    };
}