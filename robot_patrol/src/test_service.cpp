#include <rclcpp/rclcpp.hpp>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_patrol/srv/get_direction.hpp"
#include "rclcpp/qos.hpp"
#include <chrono>

using namespace std::chrono_literals;

class TestDirectionService : public rclcpp::Node
{
    using LaserScan = sensor_msgs::msg::LaserScan;
    using GetDirection = robot_patrol::srv::GetDirection;

    public:
        TestDirectionService() : Node("test_direction_client")
        {
            std::string service_name = "/direction_service";
            client_ = this->create_client<GetDirection>(service_name);

            // Wait for the service to be available (checks every second)
            while (!client_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                    return;
                }
            }

            RCLCPP_INFO(this->get_logger(), "Client Ready");

            auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);
            // Create laser subscriber
            laser_subscriber_ = this->create_subscription<LaserScan>(
                "/fastbot_1/scan",
                qos,
                std::bind(&TestDirectionService::laserscan_callback, this, std::placeholders::_1)
            );

            // Create control callback loop at 10Hz
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100), std::bind(&TestDirectionService::check_direction, this));
        }
    
    private:
        rclcpp::TimerBase::SharedPtr timer_;
        sensor_msgs::msg::LaserScan latest_scan_;
        rclcpp::Client<GetDirection>::SharedPtr client_;
        rclcpp::Subscription<LaserScan>::SharedPtr laser_subscriber_;

        void  laserscan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
        {
            latest_scan_ = *msg;
        }

        void check_direction()
        {
            if (latest_scan_.ranges.empty()) return;

            auto request = std::make_shared<GetDirection::Request>();
            request->laser_data = latest_scan_;
            
            RCLCPP_INFO(this->get_logger(), "Request Sent");
            client_->async_send_request(
                request,
                [this](rclcpp::Client<GetDirection>::SharedFuture future) {
                    RCLCPP_INFO(this->get_logger(), "Response Received");
                    auto response = future.get();
                    RCLCPP_INFO(this->get_logger(), "Direction: %s",
                                response->direction.c_str());
                });
        }
};


int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TestDirectionService>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
