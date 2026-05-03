#include "robot_model.hpp"
#include "dh_transform.hpp"

#include <stdexcept>

void RobotModel::addJoint(const DHParam& joint)
{
    joints_.push_back(joint);
}

std::size_t RobotModel::dof() const
{
    return joints_.size();
}

Eigen::Matrix4d RobotModel::forwardKinematics(
    const std::vector<double>& q) const
{
    if (q.size() != joints_.size())
    {
        throw std::runtime_error(
            "forwardKinematics failed: q size does not match robot DOF");
    }

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        const DHParam& joint = joints_[i];

        double theta = joint.theta_offset;
        double d = joint.d;

        if (joint.type == JointType::Revolute)
        {
            theta += q[i];
        }
        else if (joint.type == JointType::Prismatic)
        {
            d += q[i];
        }
        else
        {
            throw std::runtime_error("Unknown joint type");
        }

        const Eigen::Matrix4d A_i =
            dhTransform(
                joint.a,
                joint.alpha,
                d,
                theta);

        T = T * A_i;
    }

    return T;
}

Eigen::Vector3d RobotModel::endEffectorPosition(
    const std::vector<double>& q) const
{
    const Eigen::Matrix4d T = forwardKinematics(q);

    return T.block<3, 1>(0, 3);
}

Eigen::Matrix3d RobotModel::endEffectorRotation(
    const std::vector<double>& q) const
{
    const Eigen::Matrix4d T = forwardKinematics(q);

    return T.block<3, 3>(0, 0);
}