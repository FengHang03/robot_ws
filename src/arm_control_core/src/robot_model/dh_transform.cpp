# include "dh_transform.hpp"

# include <cmath>

Eigen::Matrix4d rotZ(double theta)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    const double c = std::cos(theta);
    const double s = std::sin(theta);

    T(0, 0) = c;
    T(0, 1) = -s;
    T(1, 0) = s;
    T(1, 1) = c;

    return T;
}

Eigen::Matrix4d rotX(double theta)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    const double c = std::cos(theta);
    const double s = std::sin(theta);

    T(1, 1) = c;
    T(1, 2) = -s;
    T(2, 1) = s;
    T(2, 2) = c;

    return T;
}

Eigen::Matrix4d transX(double length)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    T(0,3) = length;

    return T;
}

Eigen::Matrix4d transZ(double length)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    T(2,3) = length;

    return T;
}

Eigen::Matrix4d dhTransform(
    double a, double alpha,
    double d, double theta )
{
    return rotZ(theta)
         * transZ(d)
         * transX(a)
         * rotX(alpha);
}