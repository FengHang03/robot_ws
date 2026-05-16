#pragma once
#include <Eigen/Dense>

#include <vector>

enum class TimeScalingType {
    Linear,
    Cubic,
    Quintic
};

struct TrajectoryPoint {
    double time;
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
};

double linearTimeScaling(double tau);

double cubicTimeScaling(double tau);

double quinticTimeScaling(double tau);

double computeTimeScaling(
    double tau,
    TimeScalingType type
);

std::vector<TrajectoryPoint> generateCartesianLineTrajectory(
    const Eigen::Vector3d& start_position,
    const Eigen::Vector3d& target_position,
    double duration,
    double dt,
    TimeScalingType scaling_type
);

double computeTimeScalingDerivative(
    double tau,
    TimeScalingType type);