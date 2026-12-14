#pragma once
#include <nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp>
#include <nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
namespace fwmid_turn_controller {
// Latest data is allowed, old data is not. Never restamp the localization output.
geometry_msgs::msg::PoseStamped freshTransform(
  tf2_ros::Buffer & tf, rclcpp::Clock & clock,
  const geometry_msgs::msg::PoseStamped & source, const std::string & target);
class RotationShim : public nav2_rotation_shim_controller::RotationShimController {
public:
 void activate() override;
 geometry_msgs::msg::TwistStamped computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::Twist &,
  nav2_core::GoalChecker *) override;
private:
 std::chrono::steady_clock::time_point last_call_{};
};
class PurePursuit : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController {
public:
 void activate() override;
 geometry_msgs::msg::TwistStamped computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::Twist &,
  nav2_core::GoalChecker *) override;
private:
 double last_command_wz_{0.0};
 std::chrono::steady_clock::time_point last_call_{};
};
}
