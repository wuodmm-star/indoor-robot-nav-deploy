// FW-mid 2026-10-16：沿门轴直行（窄门 v2 直穿用）。
// 和 Nav2 DriveOnHeading 一样往前开、带碰撞检查，但会按 横偏/车头偏角 修正方向；修正量小于底盘死区（行驶中 < 2°/s 不执行）时
// 改成"按最小有效角速度 w_min 打一下 / 不打"，保证修正指令底盘真的执行。
// 动作类型复用 nav2_msgs/DriveOnHeading：target.x = 沿门轴要走的距离；target.y = 出发时车相对门轴的横偏（左正）；
// target.z = 出发时车头偏角（车 yaw − 门轴 yaw，rad）；speed = 前进速度。
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "tf2/utils.h"

namespace fwmid_behaviors
{
using Action = nav2_msgs::action::DriveOnHeading;
using nav2_behaviors::Status;

static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

class AxisDrive : public nav2_behaviors::TimedBehavior<Action>
{
public:
  AxisDrive()
  : feedback_(std::make_shared<Action::Feedback>()) {}

  Status onRun(const std::shared_ptr<const Action::Goal> command) override
  {
    if (command->target.x <= 0.0 || command->speed <= 0.0) {
      RCLCPP_ERROR(logger_, "AxisDrive：target.x（距离）和 speed 必须为正");
      return Status::FAILED;
    }
    dist_ = command->target.x;
    speed_ = command->speed;
    time_allowance_ = command->time_allowance;
    end_time_ = clock_->now() + time_allowance_;
    geometry_msgs::msg::PoseStamped p0;
    if (!nav2_util::getCurrentPose(p0, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      RCLCPP_ERROR(logger_, "AxisDrive：拿不到车位姿");
      return Status::FAILED;
    }
    const double yaw0 = tf2::getYaw(p0.pose.orientation);
    axis_ = yaw0 - command->target.z;                                  // 门轴在 global_frame 里的朝向
    const double e0 = command->target.y;
    cx_ = p0.pose.position.x + e0 * std::sin(axis_);                  // 门轴上离出发点最近的点
    cy_ = p0.pose.position.y - e0 * std::cos(axis_);
    s0_ = 0.0;
    have_prev_ = false;
    w_est_ = 0.0;
    RCLCPP_INFO(logger_, "AxisDrive：沿门轴走 %.2f m（出发横偏 %+.0f mm、车头偏 %+.1f°）", dist_, e0 * 1000, command->target.z * 57.2958);
    return Status::SUCCEEDED;
  }

  Status onCycleUpdate() override
  {
    if ((end_time_ - clock_->now()).seconds() < 0.0 && time_allowance_.seconds() > 0.0) {
      stopRobot();
      RCLCPP_WARN(logger_, "AxisDrive 超时");
      return Status::FAILED;
    }
    geometry_msgs::msg::PoseStamped cur;
    if (!nav2_util::getCurrentPose(cur, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
      return Status::FAILED;
    }
    const double ux = std::cos(axis_), uy = std::sin(axis_);
    const double dx = cur.pose.position.x - cx_, dy = cur.pose.position.y - cy_;
    const double s = dx * ux + dy * uy, e = -dx * uy + dy * ux;
    const double yaw = tf2::getYaw(cur.pose.orientation);
    const double h = wrap(yaw - axis_);
    feedback_->distance_traveled = s;
    action_server_->publish_feedback(feedback_);
    const double remaining = dist_ - s;
    if (remaining <= 0.0) {
      stopRobot();
      RCLCPP_INFO(logger_, "AxisDrive：到达（横偏 %+.0f mm、车头偏 %+.1f°）", e * 1000, h * 57.2958);
      return Status::SUCCEEDED;
    }
    // 实际转速估计（底盘执行有滞后，预测前段要用它）
    const double tnow = clock_->now().seconds();
    if (have_prev_ && tnow - prev_t_ > 1e-3) {
      const double w_meas = wrap(yaw - prev_yaw_) / (tnow - prev_t_);
      w_est_ += 0.3 * (w_meas - w_est_);
    }
    have_prev_ = true; prev_t_ = tnow; prev_yaw_ = yaw;
    const double w = control(e, h);
    double v = std::min(speed_, std::sqrt(2.0 * decel_ * remaining));
    v = std::max(v, minimum_speed_);
    // 碰撞检查：往前模拟 simulate_ahead_time（不超过剩余距离）。10-16 Gazebo：原来按此刻朝向直线外推，
    // 修横偏时车头偏 5° 正往回转，直线外推的车角已经蹭到门框 → 误停。现在：前 predict_delay 秒按实测转速（底盘滞后），之后按本控制律
    geometry_msgs::msg::Pose2D p;
    p.x = cur.pose.position.x; p.y = cur.pose.position.y; p.theta = yaw;
    bool fetch = true;
    std::shared_ptr<nav2_costmap_2d::Costmap2D> cm;
    if (cell_center_check_) {
      try {
        cm = costmap_sub_->getCostmap();
      } catch (const std::exception & ex) {
        stopRobot();
        RCLCPP_WARN(logger_, "AxisDrive：拿不到局部代价地图（%s），停止", ex.what());
        return Status::FAILED;
      }
    }
    const double dt = 1.0 / cycle_frequency_;
    double d = 0.0;
    for (int i = 1; i <= static_cast<int>(cycle_frequency_ * simulate_ahead_time_); ++i) {
      double wi = w_est_;
      if (i * dt > predict_delay_) {
        const double dxp = p.x - cx_, dyp = p.y - cy_;
        wi = control(-dxp * uy + dyp * ux, wrap(p.theta - axis_));
      }
      p.theta = wrap(p.theta + wi * dt);
      p.x += v * dt * std::cos(p.theta);
      p.y += v * dt * std::sin(p.theta);
      d += v * dt;
      if (d > remaining) {break;}
      double bx = 0.0, by = 0.0;
      if (cell_center_check_ ? !bodyFree(*cm, p, bx, by) : !collision_checker_->isCollisionFree(p, fetch)) {
        stopRobot();
        if (cell_center_check_) {
          RCLCPP_WARN(logger_, "AxisDrive：前方有障碍（横偏 %+.0f mm、车头偏 %+.1f°；%.1f s 后致命格在车身系 前 %+.2f 左 %+.2f m），停止",
            e * 1000, h * 57.2958, i * dt, bx, by);
        } else {
          RCLCPP_WARN(logger_, "AxisDrive：前方有障碍（横偏 %+.0f mm、车头偏 %+.1f°），停止", e * 1000, h * 57.2958);
        }
        return Status::FAILED;
      }
      fetch = false;
    }
    auto cmd = std::make_unique<geometry_msgs::msg::Twist>();
    cmd->linear.x = v;
    cmd->angular.z = w;
    vel_pub_->publish(std::move(cmd));
    return Status::RUNNING;
  }

protected:
  // 格子中心碰撞检查（10-17）：致命格（≥254，含未知）的格子中心落在车身矩形（含 padding）里才算撞。
  // Nav2 自带的检查是"车身外轮廓线经过的格子"，轮廓线擦到格子边就算撞，总是多算最多一整格（5 cm）。
  // Gazebo 实测：门框在代价地图里有 1~3 格往门洞里凸 ~5 cm，车居中（横偏 < 1 cm）也被判撞，17 次直穿 11 次误停，
  // 退回 Nav2 后反而只离墙 2 cm 过门。格子中心法误差 ±半格（2.5 cm）、不偏向一边；padding 1 cm 照留。
  bool bodyFree(const nav2_costmap_2d::Costmap2D & cm, const geometry_msgs::msg::Pose2D & p, double & hx, double & hy) const
  {
    const double c = std::cos(p.theta), s = std::sin(p.theta);
    const double r = std::hypot(std::max(body_front_, body_rear_) + padding_, body_half_width_ + padding_);
    int i0, j0, i1, j1;
    cm.worldToMapNoBounds(p.x - r, p.y - r, i0, j0);
    cm.worldToMapNoBounds(p.x + r, p.y + r, i1, j1);
    const int nx = static_cast<int>(cm.getSizeInCellsX()), ny = static_cast<int>(cm.getSizeInCellsY());
    if (i0 < 0 || j0 < 0 || i1 >= nx || j1 >= ny) {hx = hy = 0.0; return false;}   // 车身出了局部地图：当撞（同 Nav2）
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        if (cm.getCost(i, j) < nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
        double wx, wy;
        cm.mapToWorld(i, j, wx, wy);                                   // 格子中心
        const double bx = c * (wx - p.x) + s * (wy - p.y), by = -s * (wx - p.x) + c * (wy - p.y);
        if (bx >= -body_rear_ - padding_ && bx <= body_front_ + padding_ && std::fabs(by) <= body_half_width_ + padding_) {
          hx = bx; hy = by;
          return false;
        }
      }
    }
    return true;
  }

  // 方向修正：想要的车头偏角 = −atan(k_e·横偏)（限 ±h_max），角速度 = k_h·(想要 − 现在)
  double control(double e, double h) const
  {
    const double h_des = std::clamp(-std::atan(k_e_ * e), -h_max_, h_max_);
    double w = std::clamp(k_h_ * (h_des - h), -w_max_, w_max_);
    if (std::fabs(w) < w_min_) {                                       // 底盘死区：小于 w_min 的转向不执行
      w = std::fabs(h_des - h) > tol_h_ ? std::copysign(w_min_, h_des - h) : 0.0;
    }
    return w;
  }

  void onConfigure() override
  {
    auto node = node_.lock();
    auto get = [&](const std::string & k, double d, double & out) {
        nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + "." + k, rclcpp::ParameterValue(d));
        node->get_parameter(behavior_name_ + "." + k, out);
      };
    nav2_util::declare_parameter_if_not_declared(node, "simulate_ahead_time", rclcpp::ParameterValue(2.0));
    node->get_parameter("simulate_ahead_time", simulate_ahead_time_);
    get("k_e", 1.5, k_e_);                // rad/m
    get("k_h", 1.5, k_h_);                // 1/s
    double h_max_deg = 6.0, tol_deg = 0.6;
    get("h_max_deg", 6.0, h_max_deg);
    get("tol_h_deg", 0.6, tol_deg);
    h_max_ = h_max_deg * M_PI / 180.0;
    tol_h_ = tol_deg * M_PI / 180.0;
    get("w_min", 0.04, w_min_);           // rad/s（实测死区 2°/s = 0.035）
    get("w_max", 0.15, w_max_);
    get("minimum_speed", 0.03, minimum_speed_);
    get("deceleration", 0.2, decel_);
    get("predict_delay", 0.5, predict_delay_);   // s：碰撞预测里前这么久按实测转速（底盘转向起效滞后）
    // 碰撞检查方式：nav2 = Nav2 自带（轮廓线擦格子就算撞）；cell_center = 格子中心落进车身才算（见 bodyFree）
    std::string mode = "nav2";
    nav2_util::declare_parameter_if_not_declared(node, behavior_name_ + ".collision_check", rclcpp::ParameterValue(mode));
    node->get_parameter(behavior_name_ + ".collision_check", mode);
    cell_center_check_ = (mode == "cell_center");
    get("body_front", 0.34, body_front_);          // 车身矩形（base_link 系）：与 local_costmap footprint 一致
    get("body_rear", 0.34, body_rear_);
    get("body_half_width", 0.275, body_half_width_);
    get("padding", 0.01, padding_);                // = footprint_padding
    std::string topic = "local_costmap/costmap_raw";
    nav2_util::declare_parameter_if_not_declared(node, "costmap_topic", rclcpp::ParameterValue(topic));
    node->get_parameter("costmap_topic", topic);
    if (cell_center_check_) {
      costmap_sub_ = std::make_shared<nav2_costmap_2d::CostmapSubscriber>(node_, topic);
    }
    RCLCPP_INFO(logger_, "AxisDrive：碰撞检查 = %s", cell_center_check_ ? "格子中心" : "Nav2 轮廓线");
  }

  Action::Feedback::SharedPtr feedback_;
  double dist_{0}, speed_{0}, axis_{0}, cx_{0}, cy_{0}, s0_{0};
  double simulate_ahead_time_{2.0}, k_e_{1.5}, k_h_{1.5}, h_max_{0.1}, tol_h_{0.01}, w_min_{0.04}, w_max_{0.15};
  double minimum_speed_{0.03}, decel_{0.2}, predict_delay_{0.5};
  bool cell_center_check_{false};
  double body_front_{0.34}, body_rear_{0.34}, body_half_width_{0.275}, padding_{0.01};
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  bool have_prev_{false};
  double prev_t_{0}, prev_yaw_{0}, w_est_{0};
  rclcpp::Duration time_allowance_{0, 0};
  rclcpp::Time end_time_;
};
}  // namespace fwmid_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fwmid_behaviors::AxisDrive, nav2_core::Behavior)
