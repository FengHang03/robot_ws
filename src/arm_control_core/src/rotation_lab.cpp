# include <iostream>
# include <Eigen/Dense>

int main()
{
    Eigen::Vector3d v(1.0, 2.0, 3.0);

    double alpha = M_PI / 2.0;
    double beta = M_PI / 4.0;
    double gamma = 0.0;

    Eigen::Matrix3d Rx = Eigen::AngleAxisd(alpha, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Matrix3d Ry = Eigen::AngleAxisd(beta, Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Matrix3d Rz = Eigen::AngleAxisd(gamma, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    Eigen::Matrix3d R_fixed_xyz = Rz * Ry * Rx;
    Eigen::Matrix3d R_body_zyx = Rz * Ry * Rx;

    Eigen::Vector3d v_fixed = R_fixed_xyz * v;
    Eigen::Vector3d v_body  = R_body_zyx * v;

    std::cout << "R_fixed_xyz:\n" << R_fixed_xyz << "\n\n";
    std::cout << "R_body_zyx:\n" << R_body_zyx << "\n\n";

    std::cout << "v_fixed:\n" << v_fixed << "\n\n";
    std::cout << "v_body:\n" << v_body << "\n\n";

    std::cout << "Difference between R_fixed_xyz and R_body_zyx:\n"
              << R_fixed_xyz - R_body_zyx << "\n\n";


    // 2. Verify that the rotation matrix does not satisfy the commutative law

    alpha = M_PI / 6.0;
    beta = M_PI / 4.0;

    Eigen::Matrix3d Rx1 = Eigen::AngleAxisd(alpha, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Matrix3d Ry1 = Eigen::AngleAxisd(beta, Eigen::Vector3d::UnitY()).toRotationMatrix();

    Eigen::Matrix3d R1 = Rx1 * Ry1;
    Eigen::Matrix3d R2 = Ry1 * Rx1;

    std::cout << "Difference:\n" << R1 - R2 << std::endl;

    // 3. Implement the Rodrigues formula for any aixs
    
    double theta = M_PI / 3.0;
    
    Eigen::Vector3d axis(1.0, 1.0, 1.0);
    Eigen::Vector3d k = axis.normalized();

    Eigen::Matrix3d K;
    K <<    0.0,   -k.z(),   k.y(),
            k.z(),  0.0,    -k.x(),
            -k.y(), k.x(),  0.0;

    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    Eigen::Matrix3d R_rodrigues = 
            I * std::cos(theta)
            + (1.0 - std::cos(theta)) * (k * k.transpose())
            + K * std::sin(theta);

    std::cout << "\nR_rodrigues:\n" << R_rodrigues << std::endl;
    std::cout << "\nR^T * R:\n"
            << R_rodrigues.transpose() * R_rodrigues << std::endl;

    std::cout << "\ndet(R): "
            << R_rodrigues.determinant() << std::endl;

    std::cout << "\nR * k:\n"
            << R_rodrigues * k << std::endl;

    std::cout << "\nk:\n"
            << k << std::endl;

    std::cout << "\nR*k - k:\n"
          << R_rodrigues * k - k << std::endl;

    // 4. Quaternion / Euler parameters

    double w = std::cos(theta / 2.0);
    double x = k.x() * std::sin(theta / 2.0);
    double y = k.y() * std::sin(theta / 2.0);
    double z = k.z() * std::sin(theta / 2.0);

    Eigen::Quaterniond q(w, x, y, z);
    q.normalize();

    Eigen::Matrix3d R_quaternion = q.toRotationMatrix();

    std::cout << "\nQuaternion coefficients [x y z w]:\n"
            << q.coeffs().transpose() << std::endl;

    std::cout << "\nR_quaternion:\n" << R_quaternion << std::endl;

    std::cout << "\nR_rodrigues - R_quaternion:\n"
            << R_rodrigues - R_quaternion << std::endl;
}