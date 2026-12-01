#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription_options.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_patrol/srv/get_direction.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>

using namespace std::chrono_literals;

class Patrol : public rclcpp::Node
{
    using GetDirection = robot_patrol::srv::GetDirection;

    public:
        Patrol(): Node("patrol_node")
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

            // Create callback group
            callback_group_ = this->create_callback_group(
                        rclcpp::CallbackGroupType::Reentrant);
            rclcpp::SubscriptionOptions sub_options;
            sub_options.callback_group = callback_group_;

            // Create laser subscriber
            laser_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/fastbot_1/scan",
                qos,
                std::bind(&Patrol::laserscan_callback, this, std::placeholders::_1),
                sub_options
            );

            // Create movement publisher
            publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/fastbot_1/cmd_vel", 10);

            // Create control callback loop at 10Hz
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100), std::bind(&Patrol::control_callback, this),
                callback_group_);
        }

    private:
        std::mutex data_mutex_;
        sensor_msgs::msg::LaserScan latest_scan_;

        rclcpp::Client<GetDirection>::SharedPtr client_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::CallbackGroup::SharedPtr callback_group_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
            laser_subscriber_;

        void laserscan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            latest_scan_ = *msg;
        }

        void control_callback()
        {
            sensor_msgs::msg::LaserScan scan;
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                if (latest_scan_.ranges.empty())
                    return;
                scan = latest_scan_;
            }

            auto request = std::make_shared<GetDirection::Request>();
            request->laser_data = scan;
            
            RCLCPP_INFO(this->get_logger(), "Request Sent");
            client_->async_send_request(
                request,
                [this](rclcpp::Client<GetDirection>::SharedFuture future) {
                    RCLCPP_INFO(this->get_logger(), "Respone Received");
                    auto direction = future.get()->direction;
                    if (!direction.empty())
                        this->move_robot(direction);
                    else
                        RCLCPP_ERROR(this->get_logger(), "Failed to get response");
                });
        }

        void move_robot(const std::string move)
        {
            auto action = geometry_msgs::msg::Twist();

            if (move == "forward")
            {
                action.linear.x = 0.1;
                action.angular.z = 0.0;
            }
            else if (move == "right" || move == "left")
            {
                action.linear.x = 0.05;
                action.angular.z = move == "right" ? -0.5 : 0.5;
            } else {
                RCLCPP_ERROR(this->get_logger(), "Robot move action not supported");
            }

            publisher_->publish(action);
        }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Patrol>();

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      2);

    executor.add_node(node);

    try {
      executor.spin();
    } catch (const std::exception &e) {
      RCLCPP_ERROR(node->get_logger(), "Exception: %s", e.what());
    }

    rclcpp::shutdown();
    return 0;
}