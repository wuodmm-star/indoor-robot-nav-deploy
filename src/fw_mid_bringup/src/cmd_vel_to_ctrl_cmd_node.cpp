// cmd_vel -> ctrl_cmd（速度指令 -> 底盘 CAN 指令）—— scripts/cmd_vel_to_ctrl_cmd.py 的 C++ 版，逻辑逐行相同。
// 2026-10-27 降负载（用户："全部用 c++ 来部署"）：Python 版 0.04 核；参数名 / 默认值 / 话题 / QoS 深度都不变，Python 版留着备切回。
// 单位约定：/cmd_vel.angular.z rad/s -> /ctrl_cmd.ctrl_cmd_z_angular deg/s（本节点负责换算）
// 底盘从静止到动起来有 0.5 s 以上的延迟：非零指令至少保持 hold 秒；超过 hold 秒没有新指令自动发零速（看门狗）。
// 全向（横移）模式：enable_lateral 默认 false（y 丢弃、档位固定）；打开时只在"没有前进/转向分量"时切 crab 档。
// 单线程执行器：速度回调和定时器不会并发，不用锁（Python 版的 Lock 是为多线程执行器留的）。
// 2026-10-28 原地转死区（用户："转弯的部分发布时间和控制时间冲突，造成过度转弯"）：4 趟巡逻 33 次原地转实测——
//   0.3 rad/s 的原地转：底盘晚 1.2~1.7 s 起转、停指令后 0.3~0.5 s 停，可控；
//   < ~0.1 rad/s 的纯原地转（Nav2 的小修正）：底盘要么不转，要么晚 2.5~3 s 才转、转起来停不准（指令 −8° 实转 −20°、方向反了的都有）。
//   所以纯原地转（|x|、|y| 都 < spin_x_eps）且 0 < |z| < spin_min_wz 的指令置零；行驶中转向不受影响。spin_min_wz:=0 关。
// 2026-10-29 改为默认关（spin_min_wz 0）：查清固件规则后，固件行为模型（fwsim_mj/fwchassis.py，10-27 bag 校准）里这个死区有害——
//   导航收尾的小转速被拦掉，32 次只完成 8 次、停在差 2~3°。10-28 辨识出的"原地死区"很可能是下面 x 抖动造成的假象。
// 2026-10-29 转弯时 x 置零（spin_snap_x，默认 0.01 m/s）：FW-mid 固件判原地转 / 行驶只看 x 的总线值是否为 0（1 mm/s 分辨率），
//   与 z 大小无关。Nav2 / MPPI 收尾时混 1~5 mm/s 的 x（车根本不走），固件就在"原地转姿态"（右轮 −136°）和"行驶几何"之间
//   来回打轮（10-27 bag 11.35 s、16.35~17.05 s 实测；模型里平均每次转弯 33 次）。|x|、|y| < spin_snap_x 且 z ≠ 0 时 x = 0，
//   固件稳定在原地转姿态：模型里切换降到 3.6 次、终差 0.8° → 0.4°。spin_snap_x:=0 关。
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "motion_mode_guard.hpp"
#include <rclcpp/rclcpp.hpp>
#include <yhs_can_msgs/msg/ctrl_cmd.hpp>

struct Cmd { double x, y, z; bool station{false}; };

class CmdVelToCtrlCmd : public rclcpp::Node
{
public:
  CmdVelToCtrlCmd() : Node("cmd_vel_to_ctrl_cmd")
  {
    mode_guard_enabled_ = declare_parameter("enable_motion_mode_guard", true);
    const double stable = declare_parameter("motion_mode_confirm_s", 0.30);
    const double stop = declare_parameter("motion_mode_stop_s", 0.50);
    if (!std::isfinite(stable) || stable < 0.1 || stable > 2.0 ||
        !std::isfinite(stop) || stop < 0.3 || stop > 2.0) {
      throw std::invalid_argument("invalid motion mode confirmation/stop duration");
    }
    mode_guard_ = std::make_unique<MotionModeGuard>(stable, stop);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const double t = steadySeconds();
        const auto &v = m->twist.twist;
        const double age = (now() - rclcpp::Time(m->header.stamp)).seconds();
        const bool stopped = std::isfinite(v.linear.x) && std::isfinite(v.linear.y) &&
          std::isfinite(v.angular.z) && std::hypot(v.linear.x, v.linear.y) < 0.01 &&
          std::fabs(v.angular.z) < 0.03 && age >= -0.1 && age <= 0.25;
        if (!stopped) stopped_since_ = -1.;
        else if (stopped_since_ < 0. || t - odom_received_ > 0.20) stopped_since_ = t;
        odom_received_ = t;
      });
    max_command_wz_ = declare_parameter("max_command_wz", 0.3);
    if (!std::isfinite(max_command_wz_) || max_command_wz_ <= 0.0) {
      throw std::invalid_argument("max_command_wz must be finite and positive");
    }
    station_enabled_ = declare_parameter("enable_station_diagonal", false);
    gear_ = static_cast<int>(declare_parameter("gear", 6));
    enable_lateral_ = declare_parameter("enable_lateral", false);
    crab_gear_ = static_cast<int>(declare_parameter("crab_gear", 8));
    crab_threshold_ = declare_parameter("crab_threshold", 0.01);
    crab_requires_still_ = declare_parameter("crab_requires_still", true);
    const double min_active = declare_parameter("minimum_active_duration", 0.8);
    const double timeout = declare_parameter("cmd_timeout", 0.8);
    const double rate = declare_parameter("publish_rate", 20.0);
    hold_ = std::max(min_active, timeout);   // 保持时间取两者较大值，保证"至少保持 0.8s"和"0.8s 看门狗"同时成立
    spin_min_wz_ = declare_parameter("spin_min_wz", 0.0);       // rad/s；10-29 起默认关（原 0.10 ≈ 5.7°/s）
    spin_x_eps_ = declare_parameter("spin_x_eps", 0.01);        // m/s：比这小算"纯原地转"
    spin_snap_x_ = declare_parameter("spin_snap_x", 0.01);      // m/s：转弯时比这小的 x 置零（固件只认 x == 0 为原地转）
    pub_ = create_publisher<yhs_can_msgs::msg::CtrlCmd>("/ctrl_cmd", 5);
    sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 5, std::bind(&CmdVelToCtrlCmd::onCmdVel, this, std::placeholders::_1));
    station_sub_ = create_subscription<geometry_msgs::msg::Twist>("/station_cmd_vel", 5,
      std::bind(&CmdVelToCtrlCmd::onStationCmdVel, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), std::bind(&CmdVelToCtrlCmd::onTimer, this));
    RCLCPP_INFO(get_logger(), "cmd_vel_to_ctrl_cmd（C++）已启动: gear=%d hold=%.2fs 横移=%s(crab gear %d)",
                gear_, hold_, enable_lateral_ ? "开" : "关", crab_gear_);
  }

  void publish(double x, double y, double z, bool station = false)
  {
    if (spin_snap_x_ > 0.0 && std::fabs(x) < spin_snap_x_ && std::fabs(y) < spin_snap_x_ && std::fabs(z) > 1e-4) {
      x = 0.0;                                                    // 转弯时的毫米级 x：置零，固件保持原地转姿态不来回打轮
    }
    if (spin_min_wz_ > 0.0 && std::fabs(x) < spin_x_eps_ && std::fabs(y) < spin_x_eps_ && z != 0.0 && std::fabs(z) < spin_min_wz_) {
      ++spin_dropped_;                                            // 太小的纯原地转：底盘执行不了 / 延迟乱执行，置零
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "原地转死区：|z| %.3f < %.2f rad/s 的纯原地转置零（累计 %lu 拍）",
                           std::fabs(z), spin_min_wz_, static_cast<unsigned long>(spin_dropped_));
      z = 0.0;
    }
    // Hard angular cap. Scale translation by the SAME factor so Nav2's
    // collision-checked arc is preserved, traversed more slowly. Zero and
    // emergency stop bypass all smoothing; station translation is unchanged.
    if (std::fabs(z) > max_command_wz_) {
      const double scale = max_command_wz_ / std::fabs(z);
      x *= scale; y *= scale; z *= scale;
    }
    // 档位选择：需要原地横移时用 crab 档（gear 8），否则用原来的 4T4D 档（gear 6）
    int gear = gear_;
    double vy = 0.0;
    if (station && station_enabled_ && enable_lateral_) {
      gear = crab_gear_; vy = y;
    } else if (enable_lateral_ && std::fabs(y) > crab_threshold_) {
      const bool still = std::fabs(x) < 1e-4 && std::fabs(z) < 1e-4;
      if (still || !crab_requires_still_) {
        gear = crab_gear_;
        vy = y;
      }
    }
    if (station) {
      mode_guard_->station();
    } else if (mode_guard_enabled_) {
      // Classify the actual CAN command AFTER snapping, limiting and gear mapping.
      // Turning while driving stays in DRIVE; only pure rotation uses SPIN.
      int mode = 0;
      if (gear == crab_gear_ && std::hypot(x, vy) >= 1e-4) mode = vy >= 0. ? 3 : -3;
      else if (std::fabs(x) >= 1e-4) mode = x > 0. ? 1 : -1;
      else if (std::fabs(z) >= 1e-4) mode = z > 0. ? 2 : -2;
      const double t = steadySeconds();
      const bool stopped = stopped_since_ >= 0. && t - stopped_since_ >= 0.15 &&
        t - odom_received_ <= 0.20;
      if (!mode_guard_->allow(mode, t, t - nav_received_ <= 0.15, stopped)) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "运动模式切换等待：mode=%d，先零速；等待模式稳定及新鲜轮速停稳反馈", mode);
        x = vy = z = 0.;
      }
    }
    yhs_can_msgs::msg::CtrlCmd m;
    m.ctrl_cmd_gear = static_cast<uint8_t>(gear);
    m.ctrl_cmd_x_linear = static_cast<float>(x);
    m.ctrl_cmd_y_linear = static_cast<float>(vy);                  // 全向模式下的横移速度
    m.ctrl_cmd_z_angular = static_cast<float>(z * 180.0 / M_PI);   // rad/s -> deg/s
    pub_->publish(m);
  }

private:
  static double steadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  void onStationCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!station_enabled_ || !enable_lateral_) {return;}
    const double x = msg->linear.x, y = msg->linear.y, z = msg->angular.z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        std::fabs(z) > 1e-4 || std::hypot(x, y) > .06001) {
      last_cmd_.reset(); publish(0.,0.,0.); return;
    }
    if (std::hypot(x,y) < 1e-4) {
      last_cmd_.reset(); publish(0.,0.,0.); return;
    }
    // A normal navigation command owns the base until it stops/expires.
    if (last_cmd_ && !last_cmd_->station && (now()-last_time_).seconds() <= hold_) {
      return;
    }
    last_cmd_ = Cmd{x,y,0.,true}; last_time_ = now();
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const double x = msg->linear.x, y = msg->linear.y, z = msg->angular.z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        (std::fabs(x) < 1e-4 && std::fabs(y) < 1e-4 && std::fabs(z) < 1e-4)) {
      last_cmd_.reset();             // 明确的"停车"指令：立即归零
      publish(0.0, 0.0, 0.0);
      return;
    }
    nav_received_ = steadySeconds();
    last_cmd_ = Cmd{x, y, z};
    last_time_ = now();
  }

  void onTimer()
  {
    if (last_cmd_ && (now() - last_time_).seconds() > (last_cmd_->station ? .25 : hold_)) {
      last_cmd_.reset();             // 看门狗：指令太旧，停车
    }
    if (!last_cmd_) {
      publish(0.0, 0.0, 0.0);
    } else {
      publish(last_cmd_->x, last_cmd_->y, last_cmd_->z, last_cmd_->station);
    }
  }

  bool mode_guard_enabled_;
  std::unique_ptr<MotionModeGuard> mode_guard_;
  double nav_received_{-1.}, odom_received_{-1.}, stopped_since_{-1.};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  int gear_, crab_gear_;
  bool enable_lateral_, crab_requires_still_, station_enabled_;
  double max_command_wz_;
  double crab_threshold_, hold_, spin_min_wz_, spin_x_eps_, spin_snap_x_;
  uint64_t spin_dropped_ = 0;
  std::optional<Cmd> last_cmd_;
  rclcpp::Time last_time_;
  rclcpp::Publisher<yhs_can_msgs::msg::CtrlCmd>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_, station_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CmdVelToCtrlCmd>();
  rclcpp::spin(node);
  node->publish(0.0, 0.0, 0.0);
  rclcpp::shutdown();
  return 0;
}
