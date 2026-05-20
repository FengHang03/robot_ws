#include "robot_model.hpp"
#include "ik_solver.hpp"
#include "trajectory_generator.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <iostream>
#include <vector>
#include <random>
#include <array>
#include <fstream>
#include <iomanip>


bool solvePositionIK(
    const RobotModel& robot,
    std::vector<double>& q,
    const Eigen::Vector3d& target_position,
    int max_iterations = 240,
    double tolerance = 1e-4
    // double step_size = 0.5
) {
    for (int iter = 0; iter < max_iterations; ++iter) {
        const Eigen::Vector3d current_position = 
            robot.endEffectorPosition(q);
        
        const Eigen::Vector3d error = 
            target_position - current_position;

        const double error_norm = error.norm();

        std::cout << "iter " << iter
                  << " error: " << error_norm << "\n";

        if (error_norm < tolerance) {
            return true;
        }

        const Eigen::MatrixXd J = 
            robot.geometricJacobian(q);

        const Eigen::MatrixXd Jv = 
            J.block(0, 0, 3, robot.dof());

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jv);
        const auto singular_values = svd.singularValues();

        const double sigma_max = singular_values(0);
        const double sigma_min = singular_values(singular_values.size() - 1);

        const double condition_number = sigma_max / std::max(sigma_min, 1e-8);

        std::cout << "singular values: "
                << svd.singularValues().transpose()
                << std::endl;
        
        std::cout << "condition number: "
                << condition_number
                << std::endl;        

        // const Eigen::VectorXd dq = 
        //     step_size * pseudoInverse(Jv) * error;
        
        double lambda = 0.01;

        const Eigen::VectorXd dq =
            dampedLeastSquares(Jv, error, lambda);

        for (std::size_t i = 0; i < q.size(); ++i) {
            q[i] += dq(i);
        }
        std::cout << "iter " << iter
          << " error: " << error_norm
          << " dq_norm: " << dq.norm()
          << "\n";
    }

    return false;
}

RobotModel createPuma560()
{
    RobotModel robot;

    // Unit: meters
    //
    // This uses the DH table from your previous PUMA560 derivation.
    // The theta_offset values represent the zero-position offsets used
    // in your convention.
    std::vector<DHParam> dh =
    {
        {
            "joint1",
            0.0,
            -M_PI / 2.0,
            0.0,
            M_PI / 2.0,
            JointType::Revolute
        },
        {
            "joint2",
            0.4318,
            0.0,
            0.14909,
            0.0,
            JointType::Revolute
        },
        {
            "joint3",
            -0.02032,
            M_PI / 2.0,
            0.0,
            M_PI / 2.0,
            JointType::Revolute
        },
        {
            "joint4",
            0.0,
            -M_PI / 2.0,
            0.43307,
            0.0,
            JointType::Revolute
        },
        {
            "joint5",
            0.0,
            M_PI / 2.0,
            0.0,
            0.0,
            JointType::Revolute
        },
        {
            "joint6",
            0.0,
            0.0,
            0.05625,
            0.0,
            JointType::Revolute
        }
    };

    for (const auto& joint : dh)
    {
        robot.addJoint(joint);
    }

    return robot;
}

class JointSampler {
public:
    using JointVec = std::array<double, 6>;

    JointSampler()
        : gen_(rd_()),
          j1_(-160.0 * M_PI / 180.0, 160.0 * M_PI / 180.0),
          j2_(-225.0 * M_PI / 180.0, 45.0 * M_PI / 180.0),
          j3_(-45.0 * M_PI / 180.0, 225.0 * M_PI / 180.0),
          j4_(-110.0 * M_PI / 180.0, 170.0 * M_PI / 180.0),
          j5_(-100.0 * M_PI / 180.0, 100.0 * M_PI / 180.0),
          j6_(-266.0 * M_PI / 180.0, 266.0 * M_PI / 180.0)
    {}

    JointVec sample()
    {
        return {
            j1_(gen_),
            j2_(gen_),
            j3_(gen_),
            j4_(gen_),
            j5_(gen_),
            j6_(gen_)
        };
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;

    std::uniform_real_distribution<double> j1_;
    std::uniform_real_distribution<double> j2_;
    std::uniform_real_distribution<double> j3_;
    std::uniform_real_distribution<double> j4_;
    std::uniform_real_distribution<double> j5_;
    std::uniform_real_distribution<double> j6_;
};

void printPose(const Eigen::Matrix4d& T)
{
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d p = T.block<3, 1>(0, 3);

    std::cout << "T06:\n" << T << "\n\n";
    std::cout << "Position [m]:\n" << p << "\n\n";
    std::cout << "Rotation:\n" << R << "\n\n";

    std::cout << "Rotation validity check:\n";
    std::cout << "R^T * R:\n" << R.transpose() * R << "\n\n";
    std::cout << "det(R): " << R.determinant() << "\n\n";
}

void checkPositionJacobianFiniteDifference (const RobotModel& robot, const std::vector<double>& q) {
    const double eps = 1e-6;

    const Eigen::Vector3d p0 = 
        robot.endEffectorPosition(q);

    const Eigen::MatrixXd J = 
        robot.geometricJacobian(q);

    std::cout <<  "Finite difference check for position Jacobian:\n";

    for (std::size_t i = 0; i < q.size(); ++i) {
        std::vector<double> q_pertured = q;
        q_pertured[i] += eps;

        const Eigen::Vector3d p1 = 
            robot.endEffectorPosition(q_pertured);

        const Eigen::Vector3d numeric_col = 
            (p1 - p0) / eps;

        const Eigen::Vector3d analytic_col = 
            J.block<3, 1>(0, i);

        std::cout << "Joint " << i + 1 << "\n";
        std::cout << "numeric : "
                  << numeric_col.transpose() << "\n";
        std::cout << "analytic: "
                  << analytic_col.transpose() << "\n";
        std::cout << "error   : "
                  << (numeric_col - analytic_col).norm() << "\n\n";
    }
}

void test_numericalIK(const RobotModel& puma,
                      std::vector<double>& q_initial,
                      Eigen::Vector3d& target_position) {

    std::vector<double> lambdas =
    {
        0.001,
        0.005,
        0.01,
        0.05,
        0.1
    };
    const double lambda = 0.01;
    std::vector<double> max_delta_qs =
    {
        0.02,
        0.05,
        0.1,
        0.2,
    };


    for (double max_delta_q : max_delta_qs)
    {
        IKOptions options;
        options.lambda = lambda;
        options.use_damped_least_squares = true;
        options.verbose = false;
        options.max_delta_q = max_delta_q;

        std::vector<JointLimit> puma_limits =
        {
            {-160.0 * M_PI / 180.0, 160.0 * M_PI / 180.0},
            {-225.0 * M_PI / 180.0,  45.0 * M_PI / 180.0},
            { -45.0 * M_PI / 180.0, 225.0 * M_PI / 180.0},
            {-110.0 * M_PI / 180.0, 170.0 * M_PI / 180.0},
            {-100.0 * M_PI / 180.0, 100.0 * M_PI / 180.0},
            {-266.0 * M_PI / 180.0, 266.0 * M_PI / 180.0}
        };

        options.use_joint_limits = true;
        options.joint_limits = puma_limits;

        IKResult result =
            solvePositionIK(
                puma,
                q_initial,
                target_position,
                options);

        std::cout << "lambda: " << lambda
                << " success: " << std::boolalpha << result.success
                << " iterations: " << result.iterations
                << " final_error: " << result.final_error
                << " max dq norm: " << result.max_dq_norm
                << " condition number range: " << result.min_condition
                << " - " << result.max_condition
                << "\n";
    }

    // std::cout << "\nIK success: "
    //         << std::boolalpha
    //         << result.success
    //         << "\n";

    // std::cout << "Iterations: "
    //         << result.iterations
    //         << "\n";

    // std::cout << "Final error: "
    //         << result.final_error
    //         << "\n";

    // std::cout << "Final q [rad]:\n";
    // for (double qi : result.q_solution)
    // {
    //     std::cout << qi << " ";
    // }
    std::cout << "\n";
}

void exportTrajectoryToCSV(
    const std::vector<TrajectoryPoint>& trajectory,
    const std::string& filename
) {
    std::ofstream file(filename);

    file << "time,x,y,z,vx,vy,vz\n";

    for (const auto& point : trajectory) {
        file << point.time << ","
             << point.position.x() << ","
             << point.position.y() << ","
             << point.position.z() << ","
             << point.velocity.x() << ","
             << point.velocity.y() << ","
             << point.velocity.z() << "\n";
    }

    file.close();

    std::cout << "Trajectory saved to "
              << filename <<"\n"; 
}


void testTrajetory(
                    Eigen::Vector3d& start_position,
                    Eigen::Vector3d& target_position) {
    
    const double duration =5.0;
    const double dt = 0.05;

    auto trajectory = 
        generateCartesianLineTrajectory(start_position, 
                                        target_position, 
                                        duration, 
                                        dt, 
                                        TimeScalingType::Quintic);

    exportTrajectoryToCSV(
                        trajectory,
                        "trajectory_points.csv");

    std::cout << "Generated trajectory points: "
              << trajectory.size()
              << "\n";

    std::cout << "Start point:\n"
              << trajectory.front().position
              << "\n\n";

    std::cout << "End point:\n"
              << trajectory.back().position
              << "\n\n";

}

struct TrackingPoint
{
    double time;

    Eigen::Vector3d desired_position;
    Eigen::Vector3d actual_position;

    double tracking_error;

    std::vector<double> q_solution;

    bool ik_success;
    int ik_iterations;
};

void exportTrackingResultToCSV(
    const std::vector<TrackingPoint>& results,
    const std::string& filename
) {
    std::ofstream file(filename);

    file << "time,"
         << "desired_x,desired_y,desired_z,"
         << "actual_x,actual_y,actual_z,"
         << "tracking_error,"
         << "ik_success,ik_iterations,"
         << "q1,q2,q3,q4,q5,q6\n";

    for (const auto& point : results)
    {
        file << point.time << ","
             << point.desired_position.x() << ","
             << point.desired_position.y() << ","
             << point.desired_position.z() << ","
             << point.actual_position.x() << ","
             << point.actual_position.y() << ","
             << point.actual_position.z() << ","
             << point.tracking_error << ","
             << point.ik_success << ","
             << point.ik_iterations;

        for (double q : point.q_solution)
        {
            file << "," << q;
        }

        file << "\n";
    }

    file.close();

    std::cout << "Tracking result saved to "
              << filename <<"\n"; 
}

std::vector<TrackingPoint> trackCartesiantTrajectory(
    const RobotModel& robot,
    const std::vector<TrajectoryPoint>& trajectory,
    const std::vector<double>& q_initial,
    const IKOptions& options
) {
    std::vector<TrackingPoint> results;
    results.reserve(trajectory.size());

    std::vector<double> q_current = q_initial;

    double max_tracking_error = 0.0;
    double sum_tracking_error = 0.0;

    for (const auto& waypoint: trajectory) {
        IKResult ik_result = 
            solvePositionIK(
                robot,
                q_current,
                waypoint.position,
                options
            );

        if (ik_result.success) {
            q_current = ik_result.q_solution;
        } else {
            std::cout << "[Warning] IK failed at time "
                      << waypoint.time
                      << ", final_error = "
                      << ik_result.final_error
                      << "\n";

            // Even if IK fails, use the best solution returned.
            q_current = ik_result.q_solution;
        }

        const Eigen::Vector3d actual_position = 
            robot.endEffectorPosition(q_current);

        const double tracking_error = 
            (waypoint.position - actual_position).norm();

        max_tracking_error = 
            std::max(max_tracking_error, tracking_error);

        results.push_back(
            {
                waypoint.time,
                waypoint.position,
                actual_position,
                tracking_error,
                q_current,
                ik_result.success,
                ik_result.iterations
            }
        );
    }

    const double mean_tracking_error = 
        sum_tracking_error / static_cast<double>(results.size());

    std::cout << "Trajectory tracking finished.\n";
    std::cout << "Total points: " << results.size() << "\n";
    std::cout << "Mean tracking error: " << mean_tracking_error << "\n";
    std::cout << "Max tracking error: " << max_tracking_error << "\n";

    return results;
}

void testTrackCartesiantTrajectory(
    RobotModel& puma,
    std::vector<double>& q_initial,
    Eigen::Vector3d& start_position,
    Eigen::Vector3d& target_position
) {
    const double duration = 5.0;
    const double dt = 0.05;

    auto trajectory = 
        generateCartesianLineTrajectory(
            start_position,
            target_position,
            duration,
            dt,
            TimeScalingType::Quintic
        );

    exportTrajectoryToCSV(
        trajectory,
        "trajectory_points.csv"
    );

    IKOptions options;
    options.max_iterations = 50;
    options.tolerance = 1e-4;
    options.step_size = 0.5;
    options.lambda = 0.01;
    options.max_delta_q = 0.05;
    options.use_damped_least_squares = true;
    options.verbose = false;

    auto tracking_results = 
        trackCartesiantTrajectory(
            puma,
            trajectory,
            q_initial,
            options
        );

    exportTrackingResultToCSV(
        tracking_results,
        "tracking_result.csv"
    );
}

void testSolvePoseIK(
    RobotModel& robot,
    const std::vector<double>& q_initial
) {
    const double lambda = 0.01;
    const double max_delta_qs = 0.05;

    IKOptions options;
    options.lambda = lambda;
    options.max_delta_q = max_delta_qs;

    Eigen::Matrix4d start_pose = 
        robot.forwardKinematics(q_initial);

    Eigen::Matrix4d target_pose = 
        start_pose;

    target_pose.block<3,1>(0,3) +=
        Eigen::Vector3d(0.05, -0.03, 0.04);

    Eigen::Matrix3d R_delta =
        Eigen::AngleAxisd(
            5.0 * M_PI / 180.0,
            Eigen::Vector3d::UnitZ()
        ).toRotationMatrix();

    target_pose.block<3,3>(0,0) =
        R_delta * start_pose.block<3,3>(0,0);

    std::cout << "Target position:\n"
              << target_pose << "\n";

    PoseIKResult result = solvePoseIK(robot, q_initial, target_pose, options);

    std::cout << "lambda: " << lambda
        << " success: " << std::boolalpha << result.success
        << " iterations: " << result.iterations
        << " final_position_error: " << result.final_position_error
        << " final_orientation_error: " << result.final_orientation_error
        << " max dq norm: " << result.max_dq_norm
        << " condition number range: " << result.min_condition
        << " - " << result.max_condition
        << "\n";
}

int main()
{
    RobotModel puma = createPuma560();

    std::cout << "PUMA560 DOF: " << puma.dof() << "\n\n";

    // q represents joint displacement from theta_offset.
    //
    // Since theta_offset already contains your convention offsets,
    // q = all zeros gives the nominal configuration defined by offsets.
    // const size_t N = 100000;
    JointSampler sampler;

    // std::ofstream csv_file("puma560_samples.csv");
    // if (!csv_file.is_open())
    // {
    //     std::cerr << "CSV文件创建失败！" << std::endl;
    //     return 1;
    // }

    // csv_file << std::fixed << std::setprecision(10);

    // csv_file << "theta1,theta2,theta3,theta4,theta5,theta6,x,y,z\n";


    // for (std::size_t sample_idx = 0; sample_idx < N; ++sample_idx)
    {
        try
        {
            std::vector<double> q_initial =
            {
                0.0,
                -M_PI / 6.0,
                M_PI / 4.0,
                0.0,
                M_PI / 6.0,
                0.0
            };

            Eigen::Vector3d start_position =
                puma.endEffectorPosition(q_initial);

            std::cout << "Start position:\n"
                    << start_position << "\n\n";

            // Eigen::Vector3d target_position =
            //     start_position + Eigen::Vector3d(0.05, -0.03, 0.04);

            // std::cout << "Target position:\n"
            //         << target_position << "\n\n";

            // test_numericalIK(puma, q_initial, start_position, target_position);
            // testTrajetory(start_position, target_position);
            // testTrackCartesiantTrajectory(puma, q_initial, start_position, target_position);
            testSolvePoseIK(puma, q_initial);
            // auto q = sampler.sample();
            // std::vector<double> q_vector(q.begin(), q.end());

            // Eigen::Matrix4d T06 = puma.forwardKinematics(q_vector);

            // Eigen::Vector3d p = T06.block<3, 1>(0, 3);

            // auto chain = puma.computeTransformChain(q_vector);

            // std::cout << "Transform chain size: "
            //         << chain.size() << "\n\n";


            // checkPositionJacobianFiniteDifference(puma, q_vector);

            // for (std::size_t i = 0; i < chain.size(); ++i)
            // {
            //     Eigen::Vector3d p = chain[i].block<3, 1>(0, 3);

            //     std::cout << "Frame " << i << " origin [m]: "
            //             << p.transpose() << "\n";
            // }

            // for (double angle : q)
            // {
            //     csv_file << angle << ",";
            // }

            // csv_file    << p.x() << ","
            //             << p.y() << ","
            //             << p.z() << "\n";
        }
        catch (const std::exception& e)
        {
            std::cerr << "Error: " << e.what() << std::endl;
            // csv_file.close();
            return 1;
        }
    }
    // csv_file.close();
    std::cout << "Random Sample Saved to puma560_samples.csv" << std::endl;

    return 0;
}
