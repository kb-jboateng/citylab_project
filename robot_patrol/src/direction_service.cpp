#include "rclcpp/rclcpp.hpp"
#include "robot_patrol/srv/get_direction.hpp"
#include <algorithm>
#include <cmath>
#include <limits.h>
#include <memory>
#include <rclcpp/logging.hpp>
#include <rclcpp/service.hpp>

class DirectionService : public rclcpp::Node 
{
  using GetDirection = robot_patrol::srv::GetDirection;

    public:
        DirectionService() : Node("direction_service") {
            service_ = this->create_service<GetDirection>(
                service_name_, std::bind(&DirectionService::direction_callback, this,
                                        std::placeholders::_1, std::placeholders::_2));

            RCLCPP_INFO(this->get_logger(), "Service Server Ready");
        }

    private:
        const float min_valid_distance_ = 0.35f;
        rclcpp::Service<GetDirection>::SharedPtr service_;
        const std::string service_name_ = "/direction_service";

        void direction_callback(const std::shared_ptr<GetDirection::Request> request,
                                std::shared_ptr<GetDirection::Response> response) 
        {
            RCLCPP_INFO(this->get_logger(), "Request Received");
            const auto &scan = request->laser_data;
            const double front_limit = M_PI / 6.0;
            const double side_limit = M_PI_2;

            double total_dist_sec_right = 0.0;
            double total_dist_sec_front = 0.0;
            double total_dist_sec_left = 0.0;

            float min_front = std::numeric_limits<float>::infinity();

            for (size_t i = 0; i < scan.ranges.size(); ++i) {
            double angle = scan.angle_min + i * scan.angle_increment;
            angle = std::atan2(std::sin(angle), std::cos(angle));

            if (std::abs(angle) > side_limit)
                continue;

            const float r = scan.ranges[i];
            if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max)
                continue;

            if (std::abs(angle) <= front_limit) {
                total_dist_sec_front += r;
                min_front = std::min(min_front, r);
            } else if (angle > 0.0)
                total_dist_sec_left += r;
            else
                total_dist_sec_right += r;
            }

            if (min_front > min_valid_distance_)
                response->direction = "forward";
            else if (total_dist_sec_left >= total_dist_sec_right)
                response->direction = "left";
            else
                response->direction = "right";

            RCLCPP_INFO(this->get_logger(), "Request Completed");

            RCLCPP_INFO(this->get_logger(),
                        "right: %.2f, front: %.2f, left: %.2f -> %s",
                        total_dist_sec_right, total_dist_sec_front, total_dist_sec_left,
                        response->direction.c_str());
        }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DirectionService>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
