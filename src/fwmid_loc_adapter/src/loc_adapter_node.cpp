// FASTLIO2_ROS2 localizer 的适配节点（2026-10-28，用户："先设初始位置，然后做适配节点并行跑"）。
// localizer 原样用自己的约定：发 map→camera_init（FAST-LIO 世界系）TF，要人调 relocalize 给 pcd 路径 + 初值（map→body）。
// 车上 TF 树里 camera_init 的父节点是 odom（静态，雷达安装位置），hdl 发 map→odom —— localizer 的 TF 直接上 /tf
// 会让 camera_init 有两个父，所以 launch 里把它的 /tf 重映射到 /localizer/tf，这里换算：
//   map→base_link = map→camera_init × /Odometry（camera_init→body）× body→base_link
//   map→odom      = map→camera_init × camera_init→odom
// mode=shadow（默认）：只发 /localizer_shadow/odom（launch 里命名空间 localizer_shadow）、每秒和 hdl 对比写 CSV，不碰 TF；
// mode=active：再发 map→odom TF（时间戳往后标 tf_time_offset，同 hdl）——要先把 hdl 关掉，否则 odom 两个父。
// 初值：/initialpose（网页"设初始位置"）→ relocalize；shadow 下开机等 hdl 连续出位姿 seed_from_hdl_after 秒后拿 hdl 当初值；
// 服务 /localizer_shadow/seed_from_hdl 手动再拿一次。
// 2026-10-29 接管（mode=active，用户选"影子定位接管"：13:50 hdl 跳 0.76 m、激光对地图只剩 6% 贴墙，localizer 74%）：
//   - 另发 /localization/pose_with_covariance（map 系车位姿）：网页本来就订这个话题（lidarloc 用的，二者不会同时跑），网页不用改；
//   - 没有 hdl 了，开机初值改用"上次位置"：配准成功期间每 2 s 把位姿写进 last_pose_file；开机 FAST-LIO 出里程计 3 s 后拿它 relocalize。
//     配不上就不出位姿（不发 map→odom，导航不会动），等网页"设初始位置"。车断电后被挪过就得手动设。
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <fstream>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "interface/srv/relocalize.hpp"

namespace
{
using Iso = Eigen::Isometry3d;

Iso from_pose(const geometry_msgs::msg::Pose & p)
{
  Iso T = Iso::Identity();
  T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized().toRotationMatrix();
  T.translation() << p.position.x, p.position.y, p.position.z;
  return T;
}

Iso from_tf(const geometry_msgs::msg::Transform & t)
{
  Iso T = Iso::Identity();
  T.linear() = Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z).normalized().toRotationMatrix();
  T.translation() << t.translation.x, t.translation.y, t.translation.z;
  return T;
}

void to_pose(const Iso & T, geometry_msgs::msg::Pose & p)
{
  const Eigen::Quaterniond q(T.rotation());
  p.position.x = T.translation().x(); p.position.y = T.translation().y(); p.position.z = T.translation().z();
  p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z(); p.orientation.w = q.w();
}

void to_tf(const Iso & T, geometry_msgs::msg::Transform & t)
{
  const Eigen::Quaterniond q(T.rotation());
  t.translation.x = T.translation().x(); t.translation.y = T.translation().y(); t.translation.z = T.translation().z();
  t.rotation.x = q.x(); t.rotation.y = q.y(); t.rotation.z = q.z(); t.rotation.w = q.w();
}

double yaw_of(const Iso & T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)); }

double secs(const builtin_interfaces::msg::Time & t) { return t.sec + t.nanosec * 1e-9; }

double wrap_deg(double a)
{
  a = std::fmod(a + 180.0, 360.0);
  return (a < 0 ? a + 360.0 : a) - 180.0;
}

struct Stamped
{
  Iso T;
  double t;
};
}  // namespace

class LocAdapter : public rclcpp::Node
{
public:
  LocAdapter() : Node("loc_adapter")
  {
    mode_ = declare_parameter("mode", std::string("shadow"));
    map_pcd_ = declare_parameter("map_pcd", std::string(""));
    // base_link→body（雷达在车上的位置）；odom→camera_init 是同一个量（bringup.launch.py 的两条静态 TF）
    const auto off = declare_parameter("lidar_offset", std::vector<double>{0.28, 0.0, 0.355});
    T_base_body_.setIdentity();
    T_base_body_.translation() << off.at(0), off.at(1), off.at(2);
    T_body_base_ = T_base_body_.inverse();
    T_ci_odom_ = T_base_body_.inverse();
    tf_offset_ = declare_parameter("tf_time_offset", 1.0);
    seed_after_ = declare_parameter("seed_from_hdl_after", 10.0);   // ≤0：不自动拿 hdl 当初值
    warn_m_ = declare_parameter("warn_diff_m", 0.5);
    std::string log_dir = declare_parameter("log_dir", std::string(""));
    if (log_dir.empty()) log_dir = std::string(std::getenv("HOME") ? std::getenv("HOME") : "/tmp") + "/fw_runs/loc_shadow";
    const bool active = mode_ == "active";
    last_pose_file_ = declare_parameter("last_pose_file", std::string(std::getenv("HOME") ? std::getenv("HOME") : "/tmp") + "/.ros/fw_last_loc_pose.txt");
    seed_from_file_ = active && declare_parameter("seed_from_last_pose", true);
    if (active) pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization/pose_with_covariance", 10);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    if (active) tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    reloc_ = create_client<interface::srv::Relocalize>("/localizer/relocalize");

    loc_tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>("/localizer/tf", 100, [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
      for (const auto & t : m->transforms) {
        if (t.child_frame_id == "camera_init") map_ci_ = from_tf(t.transform);
      }
    });
    status_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>("/localizer/align_status", 10,
      [this](std_msgs::msg::Float32MultiArray::ConstSharedPtr m) { on_status(*m); });
    lio_sub_ = create_subscription<nav_msgs::msg::Odometry>("/Odometry", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { on_lio(*m); });
    hdl_sub_ = create_subscription<nav_msgs::msg::Odometry>("/hdl_localization/odom", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      if (!hdl_since_) hdl_since_ = now().seconds();
      hdl_ = Stamped{from_pose(m->pose.pose), secs(m->header.stamp)};
      hdl_wall_ = now().seconds();
    });
    init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) { relocalize(from_pose(m->pose.pose), "网页/rviz 初始位置"); });
    seed_srv_ = create_service<std_srvs::srv::Trigger>("seed_from_hdl",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        res->success = hdl_.has_value() && now().seconds() - hdl_wall_ < 2.0;
        res->message = res->success ? "已按 hdl 当前位姿重新给 localizer 初值" : "最近 2 s 没收到 hdl 位姿";
        if (res->success) relocalize(hdl_->T, "hdl（手动）");
      });

    std::error_code ec;
    std::filesystem::create_directories(log_dir, ec);
    char name[64];
    const std::time_t tt = std::time(nullptr);
    std::strftime(name, sizeof(name), "/loc_shadow_%Y%m%d_%H%M%S.csv", std::localtime(&tt));
    csv_path_ = log_dir + name;
    csv_ = std::fopen(csv_path_.c_str(), "w");
    if (csv_) {
      std::fprintf(csv_, "wall,loc_stamp,loc_x,loc_y,loc_yaw_deg,hdl_stamp,hdl_x,hdl_y,hdl_yaw_deg,dxy_m,dyaw_deg,align_ok,rough,refine,fail_streak\n");
    } else {
      RCLCPP_WARN(get_logger(), "CSV 打不开：%s（只打日志）", csv_path_.c_str());
    }
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "localizer 适配节点：mode=%s，地图 %s，记录 %s", mode_.c_str(), map_pcd_.c_str(), csv_path_.c_str());
  }

  ~LocAdapter() override
  {
    if (csv_) std::fclose(csv_);
  }

private:
  // 11-02：FAST-LIO 被时钟跳变弄飞时，"上次位置"曾写成 (-26430, 15152)。地图只有几十米，超过 2 km 一定是错的
  static bool sane_last_pose(double x, double y)
  {
    return std::isfinite(x) && std::isfinite(y) && std::abs(x) <= 2000.0 && std::abs(y) <= 2000.0;
  }

  void relocalize(const Iso & T_map_base, const char * why)
  {
    if (map_pcd_.empty()) {
      RCLCPP_ERROR(get_logger(), "没给 map_pcd，没法 relocalize");
      return;
    }
    if (!reloc_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "localizer 的 relocalize 服务还没起来，初值（%s）这次没给上", why);
      return;
    }
    // localizer 的初值是 map→body；地面车只给 x y z + yaw，roll/pitch 交给 ICP
    const Iso T_map_body = T_map_base * T_base_body_;
    auto req = std::make_shared<interface::srv::Relocalize::Request>();
    req->pcd_path = map_pcd_;
    req->x = static_cast<float>(T_map_body.translation().x());
    req->y = static_cast<float>(T_map_body.translation().y());
    req->z = static_cast<float>(T_map_body.translation().z());
    req->yaw = static_cast<float>(yaw_of(T_map_body));
    req->pitch = req->roll = 0.0f;
    const std::string w = why;
    pending_ = true;
    reloc_->async_send_request(req, [this, w, x = T_map_base.translation().x(), y = T_map_base.translation().y(),
                                     yaw = yaw_of(T_map_base)](rclcpp::Client<interface::srv::Relocalize>::SharedFuture f) {
      pending_ = false;
      const auto r = f.get();
      if (r->success) {
        seeded_ = true;
        got_ok_ = false;          // 等新初值下第一次配准成功再出位姿
        fail_streak_ = 0;
        RCLCPP_INFO(get_logger(), "已给 localizer 初值（%s）：base_link (%.2f, %.2f) 朝 %.1f°", w.c_str(), x, y, yaw * 180.0 / M_PI);
      } else {
        RCLCPP_ERROR(get_logger(), "relocalize 失败（%s）：%s", w.c_str(), r->message.c_str());
      }
    });
  }

  void on_status(const std_msgs::msg::Float32MultiArray & m)
  {
    if (m.data.size() < 3) return;
    ok_ = m.data[0] > 0.5f;
    rough_ = m.data[1];
    refine_ = m.data[2];
    if (!seeded_) return;
    if (ok_) {
      if (!got_ok_) RCLCPP_INFO(get_logger(), "localizer 配准成功（rough %.3f / refine %.3f），开始出位姿", rough_, refine_);
      got_ok_ = true;
      fail_streak_ = 0;
    } else if (++fail_streak_ % 5 == 0) {
      RCLCPP_WARN(get_logger(), "localizer 连续 %d 次配准没过门槛（rough %.3f / refine %.3f），map→camera_init 停在上次成功的值", fail_streak_, rough_, refine_);
    }
  }

  void on_lio(const nav_msgs::msg::Odometry & m)
  {
    if (!lio_since_) lio_since_ = now().seconds();
    if (!got_ok_ || !map_ci_) return;
    const Iso T_map_base = *map_ci_ * from_pose(m.pose.pose) * T_body_base_;
    loc_ = Stamped{T_map_base, secs(m.header.stamp)};
    nav_msgs::msg::Odometry o;
    o.header.stamp = m.header.stamp;
    o.header.frame_id = "map";
    o.child_frame_id = "base_link";
    to_pose(T_map_base, o.pose.pose);
    odom_pub_->publish(o);
    if (pose_pub_) {
      geometry_msgs::msg::PoseWithCovarianceStamped p;
      p.header = o.header;
      p.pose.pose = o.pose.pose;
      pose_pub_->publish(p);
    }
    if (tf_br_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = rclcpp::Time(m.header.stamp) + rclcpp::Duration::from_seconds(tf_offset_);
      t.header.frame_id = "map";
      t.child_frame_id = "odom";
      to_tf(*map_ci_ * T_ci_odom_, t.transform);
      tf_br_->sendTransform(t);
    }
  }

  void tick()
  {
    const double nw = now().seconds();
    // 开机自动给初值：hdl 连续出位姿满 seed_from_hdl_after 秒（中间断过就重新计）
    if (hdl_since_ && nw - hdl_wall_ > 2.0) hdl_since_.reset();
    if (!seeded_ && !pending_ && seed_after_ > 0 && hdl_since_ && nw - *hdl_since_ >= seed_after_) relocalize(hdl_->T, "hdl（开机自动）");
    // 接管模式开机：FAST-LIO 出里程计满 3 s 后拿"上次位置"当初值（只试一次；配不上等网页设）
    if (seed_from_file_ && !seeded_ && !pending_ && !tried_file_ && lio_since_ && nw - *lio_since_ >= 3.0) {
      tried_file_ = true;
      std::ifstream in(last_pose_file_);
      double x, y, yaw;
      if ((in >> x >> y >> yaw) && !sane_last_pose(x, y)) {
        RCLCPP_WARN(get_logger(), "上次位置不合理（%.1f, %.1f），不用它，请在网页上设初始位置", x, y);
      } else if (in) {
        Iso T = Iso::Identity();
        T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        T.translation() << x, y, 0.0;
        relocalize(T, "上次位置（开机自动）");
      } else {
        RCLCPP_WARN(get_logger(), "没有上次位置（%s），请在网页上设初始位置", last_pose_file_.c_str());
      }
    }
    // 配准成功期间每 2 s 记一次位置，给下次开机用
    if (seed_from_file_ && got_ok_ && ok_ && loc_ && nw - last_save_ >= 2.0) {
      last_save_ = nw;
      if (sane_last_pose(loc_->T.translation().x(), loc_->T.translation().y())) {
        std::ofstream out(last_pose_file_ + ".tmp");
        out << loc_->T.translation().x() << " " << loc_->T.translation().y() << " " << yaw_of(loc_->T) << "\n";
        out.close();
        std::error_code ec;
        std::filesystem::rename(last_pose_file_ + ".tmp", last_pose_file_, ec);
      }
    }
    if (!loc_ || !hdl_) return;
    const double dx = loc_->T.translation().x() - hdl_->T.translation().x(), dy = loc_->T.translation().y() - hdl_->T.translation().y();
    const double dxy = std::hypot(dx, dy);
    const double dyaw = wrap_deg((yaw_of(loc_->T) - yaw_of(hdl_->T)) * 180.0 / M_PI);
    if (csv_) {
      std::fprintf(csv_, "%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.2f,%.3f,%.2f,%d,%.4f,%.4f,%d\n", nw, loc_->t, loc_->T.translation().x(),
                   loc_->T.translation().y(), yaw_of(loc_->T) * 180.0 / M_PI, hdl_->t, hdl_->T.translation().x(), hdl_->T.translation().y(),
                   yaw_of(hdl_->T) * 180.0 / M_PI, dxy, dyaw, ok_ ? 1 : 0, rough_, refine_, fail_streak_);
      std::fflush(csv_);
    }
    if (dxy > warn_m_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "localizer 与 hdl 差 %.2f m / %.1f°（localizer (%.2f, %.2f)，hdl (%.2f, %.2f)）", dxy, dyaw,
                           loc_->T.translation().x(), loc_->T.translation().y(), hdl_->T.translation().x(), hdl_->T.translation().y());
    }
  }

  std::string mode_, map_pcd_, csv_path_, last_pose_file_;
  bool seed_from_file_ = false, tried_file_ = false;
  double last_save_ = 0.0;
  std::optional<double> lio_since_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  Iso T_base_body_, T_body_base_, T_ci_odom_;
  double tf_offset_, seed_after_, warn_m_;
  std::optional<Iso> map_ci_;
  std::optional<Stamped> loc_, hdl_;
  std::optional<double> hdl_since_;
  double hdl_wall_ = 0.0;
  bool seeded_ = false, pending_ = false, got_ok_ = false, ok_ = false;
  float rough_ = -1.0f, refine_ = -1.0f;
  int fail_streak_ = 0;
  std::FILE * csv_ = nullptr;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;
  rclcpp::Client<interface::srv::Relocalize>::SharedPtr reloc_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr loc_tf_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr status_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_, hdl_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr seed_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocAdapter>());
  rclcpp::shutdown();
  return 0;
}
