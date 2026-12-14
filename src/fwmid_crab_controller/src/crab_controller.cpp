#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fwmid_crab_controller
{
static double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

class CrabController : public nav2_core::Controller
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent.lock(); tf_ = tf; costmap_ = costmap; name_ = name;
    auto param = [&](const std::string & key, double value) {
        nav2_util::declare_parameter_if_not_declared(node_, name + "." + key, rclcpp::ParameterValue(value));
        return node_->get_parameter(name + "." + key).as_double();
      };
    vx_ = param("forward_speed", .08); vy_ = param("lateral_speed", .05);
    wz_ = param("rotation_speed", .10); look_ = param("lookahead_distance", .18);
    switch_wait_ = param("switch_settle_s", .6);
    horizon_ = param("collision_horizon_s", 2.0);
    position_tol_ = param("position_tolerance", .10);
    yaw_tol_ = param("yaw_tolerance", .15);
    heading_tol_ = param("heading_tolerance", .05236);
    if (!(vx_ > 0 && vy_ > 0 && wz_ > 0 && look_ > 0 && switch_wait_ >= .3 && horizon_ >= 1.0)) {
      throw nav2_core::PlannerException("Invalid crab controller settings");
    }
    reset();
  }
  void cleanup() override {plan_.poses.clear(); reset();}
  void activate() override {reset();}
  void deactivate() override {reset();}
  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    speed_scale_ = limit <= 0 ? 1.0 : percentage ? std::clamp(limit / 100., 0., 1.) :
      std::clamp(limit / std::max(vx_, vy_), 0., 1.);
  }
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.empty()) {throw nav2_core::PlannerException("Empty crab route");}
    if (plan_.poses.empty() || path.header.frame_id != plan_.header.frame_id ||
      std::hypot(path.poses.back().pose.position.x - plan_.poses.back().pose.position.x,
      path.poses.back().pose.position.y - plan_.poses.back().pose.position.y) > .01 ||
      std::abs(wrap(tf2::getYaw(path.poses.back().pose.orientation) -
      tf2::getYaw(plan_.poses.back().pose.orientation))) > .01)
    {reset();}
    plan_ = path;
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker *) override
  {
    const double now = node_->now().seconds();
    geometry_msgs::msg::TwistStamped out; out.header = pose.header; out.header.stamp = node_->now();
    if (plan_.poses.empty() || !costmap_->isCurrent()) {
      throw nav2_core::PlannerException("Crab route or fresh local costmap unavailable");
    }
    if (pose.header.frame_id != costmap_->getGlobalFrameID()) {
      throw nav2_core::PlannerException("Crab robot pose frame mismatch");
    }
    const double yaw = tf2::getYaw(pose.pose.orientation);
    if (!heading_set_ || now - last_call_ > 2.0) {
      heading_ = yaw; heading_set_ = true; axis_ = 0; pending_axis_ = 0;
    }
    last_call_ = now;
    std::vector<geometry_msgs::msg::PoseStamped> path;
    path.reserve(plan_.poses.size());
    try {
      if (plan_.header.frame_id == pose.header.frame_id) {path = plan_.poses;}
      else {
        auto trans = tf_->lookupTransform(pose.header.frame_id, plan_.header.frame_id,
          tf2::TimePointZero, tf2::durationFromSec(.1));
        if (trans.header.stamp.sec != 0 && now - rclcpp::Time(trans.header.stamp).seconds() > .5) {
          throw nav2_core::PlannerException("Crab map transform is stale");
        }
        for (const auto & p : plan_.poses) {
          geometry_msgs::msg::PoseStamped q; tf2::doTransform(p, q, trans); path.push_back(q);
        }
      }
    } catch (const tf2::TransformException & ex) {
      throw nav2_core::PlannerException(ex.what());
    }
    auto * grid = costmap_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const double x = pose.pose.position.x, y = pose.pose.position.y;
    const auto goal = path.back().pose;
    const double goal_dist = std::hypot(goal.position.x - x, goal.position.y - y);
    if (!clear(x, y, yaw)) {throw nav2_core::PlannerException("Crab current footprint occupied");}
    double wanted_yaw = goal_dist <= position_tol_ ? tf2::getYaw(goal.orientation) : heading_;
    double angle = wrap(wanted_yaw - yaw);
    if (goal_dist <= position_tol_ && std::abs(angle) <= yaw_tol_) {axis_ = 0; return out;}
    if (std::abs(angle) > (goal_dist <= position_tol_ ? yaw_tol_ : heading_tol_)) {
      geometry_msgs::msg::Twist turn; turn.angular.z = std::copysign(wz_, angle);
      if (!safe(pose, turn, std::abs(angle))) {
        throw nav2_core::PlannerException("Crab rotation sweep blocked");
      }
      if (settled(3 * (angle > 0 ? 1 : -1), now, velocity)) {out.twist = turn;}
      return out;
    }
    // The global path supplies obstacle-aware waypoints; ignore tangent yaw.
    // Short pure-axis steps approximate diagonals without mixed gear commands.
    size_t nearest = 0; double nearest_d = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
      double d = std::hypot(path[i].pose.position.x - x, path[i].pose.position.y - y);
      if (d < nearest_d) {nearest = i; nearest_d = d;}
    }
    if (nearest_d > .6) {throw nav2_core::PlannerException("Crab route too far from robot");}
    size_t target = nearest; double along = 0;
    if (nearest_d < .12) {
      while (target + 1 < path.size() && along < look_) {
        along += std::hypot(path[target + 1].pose.position.x - path[target].pose.position.x,
          path[target + 1].pose.position.y - path[target].pose.position.y); ++target;
      }
    }
    const double dx = path[target].pose.position.x - x, dy = path[target].pose.position.y - y;
    const double ex = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double ey = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    int preferred = std::abs(ex) >= std::abs(ey) ? 1 : 2;
    // Hysteresis prevents wheel mode oscillation at diagonal path samples.
    if (std::abs(axis_) == 1 && std::abs(ex) > .035 && std::abs(ey) < 2 * std::abs(ex)) {preferred = 1;}
    if (std::abs(axis_) == 2 && std::abs(ey) > .035 && std::abs(ex) < 2 * std::abs(ey)) {preferred = 2;}
    for (int which : {preferred, 3 - preferred}) {
      double error = which == 1 ? ex : ey;
      if (std::abs(error) < .015) {continue;}
      geometry_msgs::msg::Twist candidate;
      double cap = (which == 1 ? vx_ : vy_) * speed_scale_;
      double speed = std::min(cap, std::max(.03, .6 * std::abs(error)));
      if (which == 1) {candidate.linear.x = std::copysign(speed, error);}
      else {candidate.linear.y = std::copysign(speed, error);}
      if (!safe(pose, candidate, std::abs(error))) {continue;}
      if (settled(which * (error > 0 ? 1 : -1), now, velocity)) {out.twist = candidate;}
      return out;
    }
    throw nav2_core::PlannerException("No collision-free pure-axis step on crab route");
  }

private:
  void reset() {heading_set_ = false; axis_ = pending_axis_ = 0; last_call_ = switch_since_ = 0;}
  bool settled(int next, double now, const geometry_msgs::msg::Twist & velocity)
  {
    if (next == axis_) {pending_axis_ = 0; return true;}
    if (next != pending_axis_) {pending_axis_ = next; switch_since_ = now;}
    if (now - switch_since_ < switch_wait_ || std::hypot(velocity.linear.x, velocity.linear.y) > .015 ||
      std::abs(velocity.angular.z) > .025) {return false;}
    axis_ = next; pending_axis_ = 0; return true;
  }
  bool clear(double x, double y, double yaw)
  {
    auto * grid = costmap_->getCostmap();
    const auto fp = costmap_->getRobotFootprint();
    if (fp.size() < 3) {return false;}
    double front = 0, rear = 0, half = 0;
    for (const auto & p : fp) {front = std::max(front, p.x); rear = std::max(rear, -p.x); half = std::max(half, std::abs(p.y));}
    // Full rectangle, including its interior; 2 cm extra margin beyond Nav2 padding.
    front += .02; rear += .02; half += .02;
    double c = std::cos(yaw), s = std::sin(yaw);
    double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
    for (double a : {-rear, front}) {for (double b : {-half, half}) {
      double px = x + c * a - s * b, py = y + s * a + c * b;
      minx = std::min(minx, px); maxx = std::max(maxx, px);
      miny = std::min(miny, py); maxy = std::max(maxy, py);
    }}
    unsigned int ix0, iy0, ix1, iy1;
    if (!grid->worldToMap(minx, miny, ix0, iy0) || !grid->worldToMap(maxx, maxy, ix1, iy1)) {return false;}
    double pad = grid->getResolution() / std::sqrt(2.);
    for (unsigned int i = ix0; i <= ix1; ++i) {for (unsigned int j = iy0; j <= iy1; ++j) {
      double px, py; grid->mapToWorld(i, j, px, py);
      double bx = c * (px - x) + s * (py - y), by = -s * (px - x) + c * (py - y);
      if (bx < -rear - pad || bx > front + pad || std::abs(by) > half + pad) {continue;}
      if (grid->getCost(i, j) >= nav2_costmap_2d::LETHAL_OBSTACLE) {return false;}
    }}
    return true;
  }
  bool safe(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & cmd, double remaining)
  {
    const double yaw = tf2::getYaw(pose.pose.orientation);
    if (cmd.angular.z != 0) {
      const double angle = std::min(remaining, std::abs(cmd.angular.z) * horizon_) + .08727;
      int count = std::max(1, static_cast<int>(std::ceil(angle / .025)));
      for (int i = 1; i <= count; ++i) {
        if (!clear(pose.pose.position.x, pose.pose.position.y, yaw + std::copysign(angle * i / count, cmd.angular.z))) {return false;}
      }
    } else {
      double speed = std::hypot(cmd.linear.x, cmd.linear.y);
      double distance = std::min(remaining, speed * horizon_) + .05;
      int count = std::max(1, static_cast<int>(std::ceil(distance / .025)));
      double wx = (std::cos(yaw) * cmd.linear.x - std::sin(yaw) * cmd.linear.y) / speed;
      double wy = (std::sin(yaw) * cmd.linear.x + std::cos(yaw) * cmd.linear.y) / speed;
      for (int i = 1; i <= count; ++i) {
        if (!clear(pose.pose.position.x + wx * distance * i / count,
          pose.pose.position.y + wy * distance * i / count, yaw)) {return false;}
      }
    }
    return true;
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  nav_msgs::msg::Path plan_;
  std::string name_;
  double vx_, vy_, wz_, look_, switch_wait_, horizon_, position_tol_, yaw_tol_, heading_tol_;
  double speed_scale_{1.0}, heading_{0}, last_call_{0}, switch_since_{0};
  bool heading_set_{false}; int axis_{0}, pending_axis_{0};
};
}  // namespace fwmid_crab_controller
PLUGINLIB_EXPORT_CLASS(fwmid_crab_controller::CrabController, nav2_core::Controller)
