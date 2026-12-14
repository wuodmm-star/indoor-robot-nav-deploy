// ctrl_fb -> /odom（+ 可选 TF odom -> base_link）—— scripts/ctrl_fb_to_odom.py 的 C++ 版，逻辑逐行相同。
// 2026-10-27 降负载（用户："继续减少负载"）：Python 版每条 /ctrl_fb（~76 Hz）都走一遍 rclpy，140 上占 0.21 核；
// 这里算法、参数、话题、QoS（深度 10）、协方差、时间戳（收到时的本机时间）都不变。
// 单位：ctrl_fb_x_linear m/s；ctrl_fb_z_angular deg/s -> rad/s。比例校正 linear_scale / angular_scale。
// TF 职责唯一：odom -> base_link 由 FAST-LIO 链路发，launch 里 publish_tf 必须为 false。
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <yhs_can_msgs/msg/ctrl_fb.hpp>

class CtrlFbToOdom : public rclcpp::Node
{
public:
  CtrlFbToOdom() : Node("ctrl_fb_to_odom")
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter("publish_tf", true);
    linear_scale_ = declare_parameter("linear_scale", 1.0);
    angular_scale_ = declare_parameter("angular_scale", 1.0);
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    if (publish_tf_) {
      br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
    sub_ = create_subscription<yhs_can_msgs::msg::CtrlFb>("/ctrl_fb", 10,
      std::bind(&CtrlFbToOdom::onFb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "ctrl_fb_to_odom（C++）已启动 (publish_tf=%s, linear_scale=%.3f, angular_scale=%.3f)",
                publish_tf_ ? "True" : "False", linear_scale_, angular_scale_);
  }

private:
  void onFb(const yhs_can_msgs::msg::CtrlFb::SharedPtr msg)
  {
    const rclcpp::Time now = get_clock()->now();
    const double vx = linear_scale_ * static_cast<double>(msg->ctrl_fb_x_linear);                  // m/s
    const double wz = angular_scale_ * static_cast<double>(msg->ctrl_fb_z_angular) * M_PI / 180.0;  // deg/s -> rad/s
    if (last_time_) {
      const double dt = (now - *last_time_).seconds();
      if (dt > 0.0 && dt < 1.0) {
        x_ += vx * std::cos(th_) * dt;
        y_ += vx * std::sin(th_) * dt;
        th_ += wz * dt;
      }
    }
    last_time_ = now;
    const double qz = std::sin(th_ / 2.0), qw = std::cos(th_ / 2.0);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.angular.z = wz;
    odom.pose.covariance[0] = odom.pose.covariance[7] = 0.05;
    odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1e6;
    odom.pose.covariance[35] = 0.1;
    odom.twist.covariance[0] = odom.twist.covariance[7] = 0.01;
    odom.twist.covariance[14] = odom.twist.covariance[21] = odom.twist.covariance[28] = 1e6;
    odom.twist.covariance[35] = 0.05;
    pub_->publish(odom);
    if (br_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = odom.header.stamp;
      t.header.frame_id = odom_frame_;
      t.child_frame_id = base_frame_;
      t.transform.translation.x = x_;
      t.transform.translation.y = y_;
      t.transform.rotation.z = qz;
      t.transform.rotation.w = qw;
      br_->sendTransform(t);
    }
  }

  std::string odom_frame_, base_frame_;
  bool publish_tf_;
  double linear_scale_, angular_scale_;
  double x_{0.0}, y_{0.0}, th_{0.0};
  std::optional<rclcpp::Time> last_time_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<yhs_can_msgs::msg::CtrlFb>::SharedPtr sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CtrlFbToOdom>());
  rclcpp::shutdown();
  return 0;
}
