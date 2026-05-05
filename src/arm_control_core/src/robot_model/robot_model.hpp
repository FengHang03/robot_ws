#pragma once
# include <Eigen/Dense>

# include <string>
# include <vector>

enum class JointType {
    Revolute,
    Prismatic
};


struct DHParam
{
    std::string name;

    double a;
    double alpha;
    double d;
    double theta_offset;

    JointType type;
};

class RobotModel
{
public:
    RobotModel() = default;

    void addJoint(const DHParam& joint);

    std::size_t dof() const;

    Eigen::Matrix4d forwardKinematics(const std::vector<double>& q) const;

    Eigen::Vector3d endEffectorPosition(
        const std::vector<double>& q) const;

    Eigen::Matrix3d endEffectorRotation(
        const std::vector<double>& q) const;

    std::vector<Eigen::Matrix4d> computeTransformChain(
    const std::vector<double>& q) const;

    Eigen::MatrixXd geometricJacobian(
    const std::vector<double>& q) const;

private:
    std::vector<DHParam> joints_;
};
