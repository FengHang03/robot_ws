# include <iostream>
# include <Eigen/Dense>

int main()
{
    // Eigen::Vector3d v(1.0, 2.0, 3.0);

    // std::cout << "Vector v:\n" << v << std::endl;

    // Eigen::Matrix3d R;

    // R << 1, 0, 0,
    //      0, 1, 0,
    //      0, 0, 1;

    // std::cout << "\nMatrix R:\n" << R << std::endl;

    // Eigen::Vector3d v_rotated = R * v;

    // std::cout << "\nRotated vector v_rotated:\n" << v_rotated << std::endl;

    double theta = M_PI / 2.0;

    Eigen::Matrix3d Rz;

    Rz <<   cos(theta), -sin(theta),    0,
            sin(theta),  cos(theta),    0,
            0,           0,             1;

    Eigen::Vector3d v(1, 0, 0);

    Eigen::Vector3d rotated = Rz * v;

    std::cout << rotated << std::endl;

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    T.block<3,3>(0,0) = Rz;

    T(0,3) = 2.0;
    T(1,3) = 1.0;

    std::cout << T << std::endl;

    Eigen::Vector4d p;

    p << 1, 0, 0, 1;

    Eigen::Vector4d transformed = T * p;
    
    std::cout << transformed << std::endl;

    return 0;
}