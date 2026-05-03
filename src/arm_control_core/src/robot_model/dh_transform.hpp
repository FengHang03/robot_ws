#pragma once

#include <Eigen/Dense>

Eigen::Matrix4d rotX(double theta);
Eigen::Matrix4d rotZ(double theta);

Eigen::Matrix4d transX(double length);
Eigen::Matrix4d transZ(double length);

Eigen::Matrix4d dhTransform(
    double a,
    double alpha,
    double d,
    double theta
);