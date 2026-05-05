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
    const auto transforms = computeTransformChain(q);
    return transforms.back();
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

std::vector<Eigen::Matrix4d> RobotModel::computeTransformChain(
    const std::vector<double>& q) const
{
    if (q.size() != joints_.size())
    {
        throw std::runtime_error(
            "computeTransformChain failed: q size does not match robot DOF");
    }

    std::vector<Eigen::Matrix4d> transforms;
    transforms.reserve(joints_.size() + 1);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    transforms.push_back(T);

    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const DHParam& joint = joints_[i];

        double theta = joint.theta_offset;
        double d = joint.d;

        if (joint.type == JointType::Prismatic) {
            d += q[i];
        }
        else if (joint.type == JointType::Revolute) {
            theta += q[i];
        }
        else {
            throw std::runtime_error("Unknow joint type.");
        }

        const Eigen::Matrix4d A_i = 
            dhTransform(
                joint.a,
                joint.alpha,
                d,
                theta);
        
        T = T * A_i;

        transforms.push_back(T);
    }

    return transforms;
}

Eigen::MatrixXd RobotModel::geometricJacobian(
    const std::vector<double>& q) const {
        if (q.size() != joints_.size())
        {
            throw std::runtime_error(
                "geometricJacobian failed: q size does not match robot DOF");
        }

        const auto transforms = computeTransformChain(q);

        const std::size_t n = joints_.size();

        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, n);

        const Eigen::Vector3d p_end =
            transforms.back().block<3, 1>(0, 3);
        
        for (std::size_t i = 0; i < n; ++i) {
            // Joint i axis and origin are expressed in base frame.
            // For standard serial chain, joint i uses frame i as parent:
            // joint 0 uses T00, joint 1 uses T01, ...
            const Eigen::Matrix4d& T_i = transforms[i];

            const Eigen::Vector3d p_i = T_i.block<3, 1>(0, 3);

            const Eigen::Vector3d z_i = T_i.block<3, 1>(0, 2);

            if (joints_[i].type == JointType::Revolute)
            {
                const Eigen::Vector3d Jv = z_i.cross(p_end - p_i);

                const Eigen::Vector3d Jw = z_i;

                J.block<3, 1>(0, i) = Jv;
                J.block<3, 1>(3, i) = Jw;
            }
            else
            {
                throw std::runtime_error("Unknown joint type");
            }
        }
        
        return J;
    }
