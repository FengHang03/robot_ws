# include <iostream>
# include <Eigen/Dense>

Eigen::Matrix4d rotZ(double theta)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    T(0,0) = std::cos(theta);
    T(0,1) = -std::sin(theta);

    T(1,0) = std::sin(theta);
    T(1,1) = std::cos(theta);

    return T;
}

Eigen::Matrix4d transX(double length)
{
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    T(0,3) = length;

    return T;
}

Eigen::Vector2d fkAnalytical(
    double theta1, double theta2,
    double l1, double l2)
{
    double x = l1 * std::cos(theta1) + l2 * std::cos(theta1 + theta2);
    double y = l1 * std::sin(theta1) + l2 * std::sin(theta1 + theta2);

    return Eigen::Vector2d(x,y);
}

Eigen::Vector2d fktransform(
    double theta1, double theta2,
    double l1, double l2 )
{

    Eigen::Matrix4d T01 = rotZ(theta1) * transX(l1);

    Eigen::Matrix4d T12 = rotZ(theta2) * transX(l2); 

    Eigen::Matrix4d T02 = T01 * T12;

    double x = T02(0,3);
    double y = T02(1,3);

    return Eigen::Vector2d(x, y);
}

// int main()
// {
//     double l1 = 1.0;
//     double l2 = 0.8;

//     double theta1 = M_PI / 6.0;
//     double theta2 = M_PI / 4.0;

//     Eigen::Vector2d p1 = fkAnalytical(theta1, theta2, l1, l2);

//     Eigen::Vector2d p2 = fktransform(theta1, theta2, l1, l2);

//     std::cout << "Analytical FK:\n"
//               << p1 << "\n\n";

//     std::cout << "Transform FK:\n"
//               << p2 << "\n\n";

//     std::cout << "Difference:\n"
//               << p1 - p2 << "\n\n";

//     return 0;
// }