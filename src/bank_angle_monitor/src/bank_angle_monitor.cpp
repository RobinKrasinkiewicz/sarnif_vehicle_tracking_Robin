#include <cmath>
#include <memory>
#include <algorithm>
#include <functional>

#include "rclcpp/rclcpp.hpp"
// Receieve PX4 Data
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "std_msgs/msg/float64.hpp"

// Independent node to not modify the existing vehicle-tracking code
class BankAngleNode : public rclcpp::Node
{
public:
    BankAngleNode() : Node("bank_angle_node")
    {
        // Publish the calculated bank angle in degrees
        bank_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/aircraft/bank_angle", 10);

        // Subscribe to PX4 aircraft attitude
        attitude_sub_ = this->create_subscription<
          // Type we want to recieve
            px4_msgs::msg::VehicleAttitude>(
            "/fmu/out/vehicle_attitude",
            rclcpp::SensorDataQoS(),
            std::bind(
                &BankAngleNode::attitudeCallback,
                this,
                std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(),
            "Bank angle monitor started");
    }

// Bank angle calculations
private:
    void attitudeCallback(
        const px4_msgs::msg::VehicleAttitude::SharedPtr msg)
    {
        // PX4 quaternion
        const double w = msg->q[0];
        const double x = msg->q[1];
        const double y = msg->q[2];
        const double z = msg->q[3];

        // Calculate roll angle (radians)
        const double sinr_cosp = 2.0 * (w * x + y * z);
        const double cosr_cosp =
            1.0 - 2.0 * (x * x + y * y);

        const double roll = std::atan2(
            sinr_cosp, cosr_cosp);

        // Convert radians to degrees
        constexpr double RAD_TO_DEG = 180.0 / std::acos(-1.0);

        std_msgs::msg::Float64 bank_msg;
        bank_msg.data = roll * RAD_TO_DEG;

      // Publish the bank angle 
        bank_pub_->publish(bank_msg);
    }

    rclcpp::Subscription<
        px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr bank_pub_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BankAngleNode>());
    rclcpp::shutdown();
    return 0;
}
