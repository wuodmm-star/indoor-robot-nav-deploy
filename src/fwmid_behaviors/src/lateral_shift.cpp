// FW-mid 2026-10-16：横移行为（窄门 v2 修横偏）。写法照 Nav2 Humble 的 DriveOnHeading，只把运动方向换成车身 y。
// 底盘要支持横移：实车 cmd_vel_to_ctrl_cmd 需 enable_lateral:=true（纯横移指令时切蟹行档 gear 8）——实车未测。
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "tf2/utils.h"

namespace fwmid_behaviors
{
using Action = nav2_msgs::action::DriveOnHeading;
using nav2_behaviors::Status;

class LateralShift : public nav2_behaviors::TimedBehavior<Action>
{
public:
  LateralShift()
  : feedback_(std::make_shared<Action::Feedback>()) {}

  Status onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    if (command->target.x != 0.0 || command->target.z != 0.0 || command->target.y == 0.0) {
      RCLCPP_ERROR(logger_, "LateralShift 只做横移：target.x、z 必须为 0，target.y 非 0");
      return Status::FAILED;
    }
    target_y_ = command->target.y;
    speed_ = std::fabs(command->speed);
    time_allowance_ = command->time_allowance;
    end_time_ = clock_->now() + time_allowance_;
    if (!nav2_util::getCurrentPose(initial_pose_, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      RCLCPP_ERROR(logger_, "LateralShift：拿不到车位姿");
      return Status::FAILED;
    }
    yaw0_ = tf2::getYaw(initial_pose_.pose.orientation);
    return Status::SUCCEEDED;
  }

  Status onCycleUpdate() override
  {
    if ((end_time_ - clock_->now()).seconds() < 0.0 && time_allowance_.seconds() > 0.0) {
      stopRobot();
      RCLCPP_WARN(logger_, "LateralShift 超时");
      return Status::FAILED;
    }
    geometry_msgs::msg::PoseStamped cur;
    if (!nav2_util::getCurrentPose(cur, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      return Status::FAILED;
    }
    // 沿出发时车身 y 轴已经横移了多少（带符号）
    const double dx = cur.pose.position.x - initial_pose_.pose.position.x;
    const double dy = cur.pose.position.y - initial_pose_.pose.position.y;
    const double moved = -dx * std::sin(yaw0_) + dy * std::cos(yaw0_);
    feedback_->distance_traveled = std::fabs(moved);
    action_server_->publish_feedback(feedback_);
    const double remaining = std::fabs(target_y_) - moved * (target_y_ > 0 ? 1.0 : -1.0);
    if (remaining <= 0.0) {
      stopRobot();
      return Status::SUCCEEDED;
    }
    double v = std::min(speed_, std::sqrt(2.0 * decel_ * remaining));
    v = std::max(v, minimum_speed_);
    const double vy = target_y_ > 0 ? v : -v;
    // 碰撞检查：沿横移方向往前推 simulate_ahead_time（不超过剩余距离）
    geometry_msgs::msg::Pose2D p;
    const double yaw = tf2::getYaw(cur.pose.orientation);
    bool fetch = true;
    for (int i = 1; i <= static_cast<int>(cycle_frequency_ * simulate_ahead_time_); ++i) {
      const double d = vy * i / cycle_frequency_;
      if (std::fabs(d) > remaining) {break;}
      p.x = cur.pose.position.x - d * std::sin(yaw);
      p.y = cur.pose.position.y + d * std::cos(yaw);
      p.theta = yaw;
      if (!collision_checker_->isCollisionFree(p, fetch)) {
        stopRobot();
        RCLCPP_WARN(logger_, "LateralShift：横移方向有障碍，停止");
        return Status::FAILED;
      }
      fetch = false;
    }
    auto cmd = std::make_unique<geometry_msgs::msg::Twist>();
    cmd->linear.y = vy;
    vel_pub_->publish(std::move(cmd));
    return Status::RUNNING;
  }

protected:
  void onConfigure() override
  {
    auto node = node_.lock();
    nav2_util::declare_parameter_if_not_declared(node, "simulate_ahead_time", rclcpp::ParameterValue(2.0));
    node->get_parameter("simulate_ahead_time", simulate_ahead_time_);
    nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + ".minimum_speed", rclcpp::ParameterValue(0.03));
    node->get_parameter(behavior_name_ + ".minimum_speed", minimum_speed_);
    nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + ".deceleration", rclcpp::ParameterValue(0.2));
    node->get_parameter(behavior_name_ + ".deceleration", decel_);
  }

  Action::Feedback::SharedPtr feedback_;
  geometry_msgs::msg::PoseStamped initial_pose_;
  double target_y_{0.0}, speed_{0.0}, yaw0_{0.0};
  double simulate_ahead_time_{2.0}, minimum_speed_{0.03}, decel_{0.2};
  rclcpp::Duration time_allowance_{0, 0};
  rclcpp::Time end_time_;
};
}  // namespace fwmid_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fwmid_behaviors::LateralShift, nav2_core::Behavior)
