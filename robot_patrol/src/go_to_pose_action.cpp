#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_patrol/action/go_to_pose.hpp"
#include <cmath>
#include <cstdlib>
#include <geometry_msgs/msg/detail/pose2_d__struct.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

enum class Outcome { Succeeded, Aborted, Canceled };
enum class RobotDirection { Forward, Left, Right, Stop };

class GoToPose : public rclcpp::Node {

  using GoToPoseAction = robot_patrol::action::GoToPose;
  using GoToPoseActionGoalHandle =
      rclcpp_action::ServerGoalHandle<GoToPoseAction>;
  using Pose2D = geometry_msgs::msg::Pose2D;
  using Twist = geometry_msgs::msg::Twist;
  using Odometry = nav_msgs::msg::Odometry;

public:
  explicit GoToPose(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("go_to_pose_action_server", options) {
    using namespace std::placeholders;
    auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);

    // Create action server
    action_server_ = rclcpp_action::create_server<GoToPoseAction>(
        this, "/go_to_pose", std::bind(&GoToPose::handle_goal, this, _1, _2),
        std::bind(&GoToPose::handle_cancel, this, _1),
        std::bind(&GoToPose::handle_accepted, this, _1));

    // Create odometry subscriber
    odometry_subsriber_ = this->create_subscription<Odometry>(
        "/odom", qos,
        std::bind(&GoToPose::odometry_callback, this, std::placeholders::_1));

    // Create movement publisher
    robot_publisher_ = this->create_publisher<Twist>("/cmd_vel", 10);

    // Publish current position once per second
    current_pos_timer_ = this->create_wall_timer(
        std::chrono::seconds(1), std::bind(&GoToPose::send_current_pos, this));

    RCLCPP_INFO(get_logger(), "Action Server Ready");
  }

private:
  bool has_ongoing_goal_ = false;
  bool has_accepted_a_goal_ = false;
  geometry_msgs::msg::Pose2D desired_pos_;
  geometry_msgs::msg::Pose2D current_pos_;
  rclcpp::Publisher<Twist>::SharedPtr robot_publisher_;
  rclcpp::Subscription<Odometry>::SharedPtr odometry_subsriber_;
  rclcpp_action::Server<GoToPoseAction>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr current_pos_timer_;
  std::shared_ptr<GoToPoseActionGoalHandle> go_to_pose_handle_;

  // action callbacks
  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &uuid,
              std::shared_ptr<const GoToPoseAction::Goal> goal) {

    (void)uuid;

    if (has_accepted_a_goal_)
      return rclcpp_action::GoalResponse::REJECT;

    desired_pos_.x = goal->goal_pos.x;
    desired_pos_.y = goal->goal_pos.y;
    desired_pos_.theta = deg_to_rad(goal->goal_pos.theta);

    RCLCPP_INFO(get_logger(),
                "Goal Received: "
                "x=%.2f, y=%.2f, theta=%.2f",
                desired_pos_.x, desired_pos_.y, desired_pos_.theta);
    has_accepted_a_goal_ = true;

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoToPoseActionGoalHandle> goal_handle) {

    (void)goal_handle;

    RCLCPP_INFO(get_logger(), "Received request to cancel goal.");

    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void
  handle_accepted(const std::shared_ptr<GoToPoseActionGoalHandle> goal_handle) {
    go_to_pose_handle_ = goal_handle;
    has_ongoing_goal_ = true;
  }

  // control callbacks
  void odometry_callback(const Odometry::SharedPtr msg) {
    if (!has_ongoing_goal_)
      return;

    if (go_to_pose_handle_->is_canceling()) {
      send_result(Outcome::Canceled);
      return;
    }

    const auto &p = msg->pose.pose.position;
    const auto &o = msg->pose.pose.orientation;

    tf2::Quaternion q(o.x, o.y, o.z, o.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    current_pos_.x = p.x;
    current_pos_.y = p.y;
    current_pos_.theta = yaw;

    auto distance_from_desired =
        std::sqrt(std::pow(current_pos_.x - desired_pos_.x, 2) +
                  std::pow(current_pos_.y - desired_pos_.y, 2));

    // using tolerance of 0.095 instead of 10 incase it stops right at the edge
    const float POSITION_TOLERANCE = 0.095;
    const float ORIENTATION_TOLERANCE = deg_to_rad(10.0);

    double angle_difference =
        normalize_angle(desired_pos_.theta - current_pos_.theta);

    if (distance_from_desired > POSITION_TOLERANCE)
      this->go_to_destination();
    else if (std::abs(angle_difference) > ORIENTATION_TOLERANCE)
      this->direct_robot(angle_difference < 0 ? RobotDirection::Right
                                              : RobotDirection::Left);
    else
      send_result(Outcome::Succeeded);
  }

  void go_to_destination() {
    // Calculate the desired angle to the origin
    double desired_yaw = std::atan2(desired_pos_.y - current_pos_.y,
                                    desired_pos_.x - current_pos_.x);

    // Calculate the difference between current yaw and desired yaw
    double yaw_error = desired_yaw - current_pos_.theta;

    yaw_error = normalize_angle(yaw_error);

    const double HEADING_TOLERANCE = 0.1;
    if (std::abs(yaw_error) > HEADING_TOLERANCE) {
      this->direct_robot(yaw_error < 0 ? RobotDirection::Right
                                       : RobotDirection::Left);
    } else {
      this->direct_robot(RobotDirection::Forward);
    }
  }

  // utils
  static double deg_to_rad(double degrees) { return degrees * M_PI / 180.0; }

  double normalize_angle(double angle) {
    // Normalize the yaw error to the range [-pi, pi]
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void send_result(Outcome outcome) {
    direct_robot(RobotDirection::Stop);

    send_current_pos();
    auto result = std::make_shared<GoToPoseAction::Result>();
    result->status = outcome == Outcome::Succeeded;

    switch (outcome) {
    case Outcome::Succeeded:
      RCLCPP_INFO(get_logger(), "Goal Completed");
      go_to_pose_handle_->succeed(result);
      break;
    case Outcome::Aborted:
      RCLCPP_ERROR(get_logger(), "Failed to reach goal :(");
      go_to_pose_handle_->abort(result);
      break;
    case Outcome::Canceled:
      RCLCPP_INFO(get_logger(), "Goal canceled.");
      go_to_pose_handle_->canceled(result);
      break;
    }

    has_ongoing_goal_ = false;
    has_accepted_a_goal_ = false;
  }

  void send_current_pos() {
    if (!has_ongoing_goal_)
      return;
    auto feedback = std::make_shared<GoToPoseAction::Feedback>();
    feedback->current_pos = current_pos_;
    go_to_pose_handle_->publish_feedback(feedback);
  }

  void direct_robot(RobotDirection direction) {
    auto action = Twist();

    if (direction == RobotDirection::Forward) {
      action.linear.x = 0.2;
      action.angular.z = 0.0;
    } else if (direction == RobotDirection::Right ||
               direction == RobotDirection::Left) {
      action.angular.z = direction == RobotDirection::Right ? -0.5 : 0.5;
    } else if (direction == RobotDirection::Stop) {
      action.linear.x = 0.0;
      action.angular.z = 0.0;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Robot direction action not supported");
    }

    robot_publisher_->publish(action);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoToPose>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
