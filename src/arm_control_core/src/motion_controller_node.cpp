#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class MotionControllerNode : public rclcpp::Node
{
    public:
        MotionControllerNode() : Node("motion_controller_node")
        {
            timer_ = this->create_wall_timer(100ms, std::bind(&MotionControllerNode::controlLoop, this));
            
            current_position_ = 0.0;
            target_position_ = 1.0; // Example target position

            velocity_ = 0.0;

            kp_ = 50.0; // Proportional gain
            dt_ = 0.1; // Time step for control loop

            RCLCPP_INFO(this->get_logger(), "Motion Controller Node has been started.");
        }

    private:
        void controlLoop()
        {
            double error = target_position_ - current_position_;
            
            double noise = ((rand() % 100) / 1000.0) - 0.05;
            double measured_position = current_position_;

            velocity_ = kp_ * error; // Proportional control

            if (velocity_ > 1.0)
                velocity_ = 1.0;

            if (velocity_ < -1.0)
                velocity_ = -1.0;

            current_position_ += velocity_ * dt_; // Update position based on velocity

            measured_position = current_position_ + noise;

            RCLCPP_INFO(this->get_logger(), "Measured Position: %.2f | Target Position: %.2f | error: %.2ff | Velocity: %.2f", 
                        measured_position, target_position_, error, velocity_);
        }

    rclcpp::TimerBase::SharedPtr timer_;

    double current_position_;
    double target_position_;
    double velocity_;
    double kp_;
    double dt_;

};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<MotionControllerNode>();

    rclcpp::spin(node);
    
    rclcpp::shutdown();
    
    return 0;
}