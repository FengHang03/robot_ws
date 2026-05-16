#include "trajectory_generator.hpp"

#include <algorithm>
#include <stdexcept>

double linearTimeScaling(double tau) {
    return tau;
}

double cubicTimeScaling(double tau) {
    return 3.0 * tau * tau
         - 2.0 * tau * tau * tau;
}

double quinticTimeScaling(double tau) {
    return 10.0 * tau * tau * tau
         - 15.0 * tau * tau * tau * tau
         + 6.0 * tau * tau * tau * tau * tau; 
}

double computeTimeScaling(
    double tau,
    TimeScalingType type
) {
    tau = std::clamp(tau, 0.0, 1.0);

    switch (type)
    {
    case TimeScalingType::Linear:
        return linearTimeScaling(tau);
    
    case TimeScalingType::Cubic:
        return cubicTimeScaling(tau);

    case TimeScalingType::Quintic:
        return quinticTimeScaling(tau);

    default:
        throw std::runtime_error(
            "Unknow time scaling type."
        );
    }
}

double linearTimeScalingDerivative(double tau) {
    (void)tau;
    return 1.0;
}

double cubicTimeScalingDerivative(double tau)
{
    return 6.0 * tau - 6.0 * tau * tau;
}

double quinticTimeScalingDerivative(double tau)
{
    return 30.0 * tau * tau
         - 60.0 * tau * tau * tau
         + 30.0 * tau * tau * tau * tau;
}

double computeTimeScalingDerivative(
    double tau,
    TimeScalingType type) {
        tau = std::clamp(tau, 0.0, 1.0);

        switch (type)
        {
            case TimeScalingType::Linear:
                return linearTimeScalingDerivative(tau);

            case TimeScalingType::Cubic:
                return cubicTimeScalingDerivative(tau);

            case TimeScalingType::Quintic:
                return quinticTimeScalingDerivative(tau);

            default:
                throw std::runtime_error(
                    "Unknown time scaling type");
        }
}

std::vector<TrajectoryPoint> generateCartesianLineTrajectory(
    const Eigen::Vector3d& start_position,
    const Eigen::Vector3d& target_position,
    double duration,
    double dt,
    TimeScalingType scaling_type
) {
    if (duration < 0.0) {
        throw std::runtime_error (
            "duration must be positive"
        );
    }

    if (dt <= 0.0) {
        throw std::runtime_error(
            "dt must be positive"
        );
    }

    std::vector<TrajectoryPoint> trajectory;

    const Eigen::Vector3d displacement = 
        target_position - start_position;

    const int num_steps = 
        static_cast<int>(duration / dt);

    trajectory.reserve(num_steps + 1);

    for (int i = 0; i <= num_steps; ++i) {
        const double t = i * dt;
        const double tau = t / duration;

        const double s = 
            computeTimeScaling(tau, scaling_type);

        const double s_dot_tau =
            computeTimeScalingDerivative(tau, scaling_type);

        const double s_dot_time =
            s_dot_tau / duration;

        const Eigen::Vector3d velocity =
            s_dot_time * displacement;

        const Eigen::Vector3d position = 
            start_position + s * displacement;

        trajectory.push_back(
            {
                t,
                position,
                velocity
            }
        );
    }

    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        trajectory[i - 1].velocity = 
            (trajectory[i].position - trajectory[i - 1].position) / dt;
    }

    if (trajectory.size() >= 2) {
        trajectory.back().velocity = 
            trajectory[trajectory.size() - 2].velocity;
    }

    return trajectory;
}
