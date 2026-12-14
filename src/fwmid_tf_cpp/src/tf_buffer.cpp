// 给 Python 节点用的 C++ TF 缓存（2026-10-28 降负载，用户："把能改成 c 的都改成 c"）。
// 起因：picker 用 Python TransformListener，每条 /tf 都在 Python 里反序列化 + 走一遍多线程执行器，
// 待命空转就占 ~15% 一个核（同结构空节点实测：带 TF 16%、去掉 TF 1%）。
// 这里在独立的 rclcpp 上下文 + 自己的线程里收 /tf、/tf_static，Python 端经 ctypes 查（fwmid_trash/cpp_tf.py）。
// 不调 rclcpp::init：不装信号处理、不初始化日志，不干扰同进程里的 rclpy。
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <tf2/buffer_core.h>
#include <tf2/exceptions.h>
#include <tf2_ros/transform_listener.h>

namespace
{
struct CppTf
{
  rclcpp::Context::SharedPtr ctx;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<tf2::BufferCore> buf;
  std::unique_ptr<tf2_ros::TransformListener> tl;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> ex;
  std::thread th;
};

void set_err(char * err, int len, const std::string & s)
{
  if (err && len > 0) std::snprintf(err, static_cast<size_t>(len), "%s", s.c_str());
}
}  // namespace

extern "C" {

// 建缓存并开始收 TF；失败返回 NULL（错误写进 err）
void * ctf_create(const char * node_name, char * err, int errlen)
{
  try {
    auto h = std::make_unique<CppTf>();
    rclcpp::InitOptions io;
    io.shutdown_on_signal = false;            // Ctrl+C 由 rclpy 处理，这边跟着 ctf_destroy 走
    io.auto_initialize_logging(false);        // 日志 rclpy 已经初始化过
    h->ctx = std::make_shared<rclcpp::Context>();
    h->ctx->init(0, nullptr, io);
    rclcpp::NodeOptions no;
    no.context(h->ctx).use_global_arguments(false).start_parameter_services(false)
      .start_parameter_event_publisher(false).enable_rosout(false);
    h->node = std::make_shared<rclcpp::Node>(node_name, no);
    h->buf = std::make_unique<tf2::BufferCore>();                  // 缓存 10 s，同 Python Buffer 默认
    h->tl = std::make_unique<tf2_ros::TransformListener>(*h->buf, h->node, false);
    rclcpp::ExecutorOptions eo;
    eo.context = h->ctx;
    h->ex = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(eo);
    h->ex->add_node(h->node);
    h->th = std::thread([p = h.get()] { p->ex->spin(); });
    return h.release();
  } catch (const std::exception & e) {
    set_err(err, errlen, e.what());
    return nullptr;
  }
}

void ctf_destroy(void * handle)
{
  auto * h = static_cast<CppTf *>(handle);
  if (!h) return;
  h->ex->cancel();
  h->ctx->shutdown("ctf_destroy");
  if (h->th.joinable()) h->th.join();
  h->ex->remove_node(h->node);
  h->tl.reset();
  h->node.reset();
  delete h;
}

// target ← source 在 stamp（0 = 最新）的变换；等最多 timeout_s 秒让它可查（同 Python Buffer.lookup_transform 的 timeout）。
// 成功返回 0：out7 = tx ty tz qx qy qz qw，stamp_ns = 变换时间戳；失败返回 -1，错误写进 err
int ctf_lookup(void * handle, const char * target, const char * source, int32_t sec, uint32_t nsec, double timeout_s,
               double * out7, int64_t * stamp_ns, char * err, int errlen)
{
  auto * h = static_cast<CppTf *>(handle);
  try {
    const tf2::TimePoint t(std::chrono::nanoseconds(static_cast<int64_t>(sec) * 1000000000LL + nsec));
    if (timeout_s > 0.0) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
      while (!h->buf->canTransform(target, source, t) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
    const auto m = h->buf->lookupTransform(target, source, t);
    const auto & tr = m.transform.translation;
    const auto & q = m.transform.rotation;
    out7[0] = tr.x; out7[1] = tr.y; out7[2] = tr.z;
    out7[3] = q.x; out7[4] = q.y; out7[5] = q.z; out7[6] = q.w;
    *stamp_ns = static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL + m.header.stamp.nanosec;
    return 0;
  } catch (const std::exception & e) {
    set_err(err, errlen, e.what());
    return -1;
  }
}

}  // extern "C"
