#include "robot_model.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <iostream>
#include <vector>
#include <random>
#include <array>
#include <fstream>
#include <iomanip>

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

    // std::vector<JointVec> generateSamples(std::size_t N) const
    // {
    //     std::vector<JointVec> samples;
    //     samples.reserve(N);

    //     std::random_device rd;
    //     std::mt19937 gen(rd());

    //     std::uniform_real_distribution<double> j1(-160.0*M_PI/180.0,  160.0*M_PI/180.0);
    //     std::uniform_real_distribution<double> j2(-225.0*M_PI/180.0,   45.0*M_PI/180.0);
    //     std::uniform_real_distribution<double> j3(-45.0*M_PI/180.0,  225.0*M_PI/180.0);
    //     std::uniform_real_distribution<double> j4(-110.0*M_PI/180.0, 170.0*M_PI/180.0);
    //     std::uniform_real_distribution<double> j5(-100.0*M_PI/180.0, 100.0*M_PI/180.0);
    //     std::uniform_real_distribution<double> j6(-266.0*M_PI/180.0, 266.0*M_PI/180.0);

    //     for (std::size_t i = 0; i < N; ++i)
    //     {
    //         JointVec sample;
    //         sample[0] = j1(gen);
    //         sample[1] = j2(gen);
    //         sample[2] = j3(gen);
    //         sample[3] = j4(gen);
    //         sample[4] = j5(gen);
    //         sample[5] = j6(gen);
    //         samples.push_back(sample);
    //     }

    //     return samples;
    // }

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
            auto q = sampler.sample();
            std::vector<double> q_vector(q.begin(), q.end());

            // Eigen::Matrix4d T06 = puma.forwardKinematics(q_vector);

            // Eigen::Vector3d p = T06.block<3, 1>(0, 3);

            auto chain = puma.computeTransformChain(q_vector);

            std::cout << "Transform chain size: "
                    << chain.size() << "\n\n";


            checkPositionJacobianFiniteDifference(puma, q_vector);

            for (std::size_t i = 0; i < chain.size(); ++i)
            {
                Eigen::Vector3d p = chain[i].block<3, 1>(0, 3);

                std::cout << "Frame " << i << " origin [m]: "
                        << p.transpose() << "\n";
            }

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
