// =============================================================
// runtime_logger_node: ROS 2 node that owns a Collector session and
// publishes 1 Hz RuntimeLogHealth.
// =============================================================

#include "runtime_logger/collector.hpp"

#include <runtime_logging_core/log_shutdown.hpp>

#include <rclcpp/rclcpp.hpp>
#include <my_project_interfaces/msg/runtime_log_config.hpp>
#include <my_project_interfaces/msg/runtime_log_health.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <sstream>
#include <string>
#include <thread>

using my_project_interfaces::msg::RuntimeLogConfig;
using my_project_interfaces::msg::RuntimeLogHealth;

namespace
{

std::string make_run_id()
{
  std::random_device rd;
  std::ostringstream os;
  os << std::hex;
  for (int i = 0; i < 4; ++i) {
    os.width(8);
    os.fill('0');
    os << rd();
  }
  return os.str();
}

}  // namespace

class RuntimeLoggerNode : public rclcpp::Node
{
public:
  RuntimeLoggerNode()
  : Node("runtime_logger_node")
  {
    enabled_ = declare_parameter<bool>("runtime_log_enabled", false);
    // Default log root is $HOME/kuka_ram_ws/data/runtime_logs so the
    // same binary works on hosts with a different username or a
    // relocated workspace without a launch override.
    const char * home = std::getenv("HOME");
    const std::string default_root =
      (home && *home) ?
        std::string(home) + "/kuka_ram_ws/data/runtime_logs" :
        "/tmp/kuka_ram_ws/data/runtime_logs";
    root_ = declare_parameter<std::string>(
      "runtime_log_root", default_root);
    socket_path_ = declare_parameter<std::string>("runtime_log_socket", "");
    buffer_bytes_ = static_cast<size_t>(declare_parameter<int>(
      "runtime_log_buffer_bytes", 8 * 1024 * 1024));
    batch_bytes_ = static_cast<uint64_t>(declare_parameter<int>(
      "runtime_log_batch_bytes", 64 * 1024));
    flush_ms_ = declare_parameter<int>("runtime_log_flush_period_ms", 100);
    sync_ms_ = declare_parameter<int>("runtime_log_sync_period_ms", 1000);
    rotate_bytes_ = static_cast<uint64_t>(declare_parameter<int>(
      "runtime_log_rotate_bytes", 64 * 1024 * 1024));
    shutdown_timeout_ms_ = declare_parameter<int>(
      "runtime_log_shutdown_timeout_ms",
      runtime_logging::kDefaultShutdownDrainMs);
    run_id_ = declare_parameter<std::string>("run_id", "");
    test_run_ = declare_parameter<bool>("runtime_log_test_run", false);
    // RSI experiment metadata; empty values are omitted from manifest.
    rsi_xml_sha256_ = declare_parameter<std::string>("rsi_xml_sha256", "");
    rsi_context_ = declare_parameter<std::string>("rsi_context", "");
    rsi_pt1_t1_ = declare_parameter<std::string>("rsi_pt1_t1", "");
    rsi_precision_ = declare_parameter<std::string>("rsi_precision", "");
    rsi_tool_base_ = declare_parameter<std::string>("rsi_tool_base", "");
    rsi_spline_config_ = declare_parameter<std::string>("rsi_spline_config", "");
    rsi_extra_json_ = declare_parameter<std::string>("rsi_extra_json", "");
    // Dispatch strategy and experiment metadata; empty values are omitted from manifest.
    dispatch_policy_ = declare_parameter<std::string>("dispatch_policy", "");
    extrude_scale_ = declare_parameter<std::string>("extrude_scale", "");
    speed_adaptive_filter_mode_ =
      declare_parameter<std::string>("speed_adaptive_filter_mode", "");
    speed_adaptive_ema_alpha_ =
      declare_parameter<std::string>("speed_adaptive_ema_alpha", "");
    speed_adaptive_deadband_mm_s_ =
      declare_parameter<std::string>("speed_adaptive_deadband_mm_s", "");
    speed_adaptive_max_v_mm_s_ =
      declare_parameter<std::string>("speed_adaptive_max_v_mm_s", "");
    speed_adaptive_max_v_tool2_mm_s_ =
      declare_parameter<std::string>("speed_adaptive_max_v_tool2_mm_s", "");
    speed_adaptive_rho_tool1_ =
      declare_parameter<std::string>("speed_adaptive_rho_tool1", "");
    speed_adaptive_rho_tool2_ =
      declare_parameter<std::string>("speed_adaptive_rho_tool2", "");
    uniform_rate_tool1_mm_per_s_ =
      declare_parameter<std::string>("uniform_rate_tool1_mm_per_s", "");
    uniform_rate_tool2_mm_per_s_ =
      declare_parameter<std::string>("uniform_rate_tool2_mm_per_s", "");
    npz_name_ = declare_parameter<std::string>("npz_name", "");
    specimen_tag_ = declare_parameter<std::string>("specimen_tag", "");
    if (run_id_.empty()) {
      run_id_ = make_run_id();
    }
    if (socket_path_.empty()) {
      socket_path_ = "/tmp/kuka_runtime_log_" + run_id_ + ".sock";
    }

    health_pub_ = create_publisher<RuntimeLogHealth>("/runtime/log_health", 10);
    config_pub_ = create_publisher<RuntimeLogConfig>(
      "/runtime/log_config",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    if (enabled_) {
      start_session();
    } else {
      RCLCPP_WARN(
        get_logger(), "runtime logging disabled by parameter; no log session");
    }

    timer_ = create_wall_timer(
      std::chrono::milliseconds(1000),
      [this]() {publish_health();});
  }

  ~RuntimeLoggerNode() override
  {
    stop_session();
  }

private:
  void start_session()
  {
    if (!manifest_.start(
        root_, run_id_,
        "kuka_ram_ws@runtime_logger_v1",
        build_config_json(), test_run_))
    {
      RCLCPP_ERROR(
        get_logger(), "无法创建运行日志会话目录 %s", manifest_.run_dir().c_str());
      session_ok_ = false;
      return;
    }
    if (!collector_.start(
        socket_path_, manifest_.run_dir(), run_id_, buffer_bytes_))
    {
      RCLCPP_ERROR(
        get_logger(), "无法启动运行日志 collector (%s)", socket_path_.c_str());
      manifest_.finalize(false, "{}", "collector_start_failed");
      session_ok_ = false;
      return;
    }
    session_ok_ = true;
    RCLCPP_INFO(
      get_logger(), "runtime log session %s at %s",
      run_id_.c_str(), manifest_.run_dir().c_str());
    publish_config();
  }

  void stop_session()
  {
    if (!session_ok_) {
      return;
    }
    // Give producers a bounded window to flush their final status frame
    // so the integrity report can distinguish clean end from a crash.
    const auto grace_ms = shutdown_timeout_ms_ +
      runtime_logging::kShutdownGraceMarginMs;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(grace_ms);
    while (!collector_.all_producers_ended() &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (!collector_.all_producers_ended()) {
      RCLCPP_WARN(
        get_logger(),
        "runtime log shutdown: producers did not finish within %d ms; "
        "session will be marked incomplete",
        grace_ms);
    }
    collector_.stop();
    const bool complete =
      collector_.total_gaps() == 0 &&
      collector_.all_producers_ended() &&
      collector_.writer().health().write_errors == 0 &&
      collector_.writer().health().sync_errors == 0;
    manifest_.finalize(
      complete, collector_.integrity_json(complete), "shutdown");
    session_ok_ = false;
  }

  void publish_health()
  {
    if (session_ok_) {
      // Republish so producers that join late or restart still converge
      // on the same run_id and socket path.
      publish_config();
    }
    RuntimeLogHealth msg;
    msg.stamp = now();
    msg.run_id = run_id_;
    msg.output_dir = session_ok_ ? manifest_.run_dir() : "";
    const auto s = collector_.stats();
    msg.recording = session_ok_;
    msg.records_received = s.accepted;
    msg.records_written = s.written;
    msg.records_durable = s.durable;
    msg.dropped_records =
      s.rejected + collector_.total_producer_drops();
    msg.gaps_detected = collector_.total_gaps();
    msg.write_errors = s.write_errors;
    msg.parse_errors = collector_.total_parse_errors();
    msg.last_write_age_s = 0.0;
    msg.last_error = collector_.writer().health().last_error;
    msg.complete = !session_ok_;
    health_pub_->publish(msg);
  }

  void publish_config()
  {
    RuntimeLogConfig msg;
    msg.enabled = enabled_;
    msg.run_id = run_id_;
    msg.socket_path = socket_path_;
    config_pub_->publish(msg);
  }

  std::string build_config_json()
  {
    auto json_escape = [](const std::string & s) -> std::string {
        std::string out;
        out.reserve(s.size() + 8);
        for (char c : s) {
          switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
              if (static_cast<unsigned char>(c) < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned char>(c));
                out += buf;
              } else {
                out += c;
              }
          }
        }
        return out;
      };
    std::ostringstream os;
    os << "{";
    bool first = true;
    auto field = [&](const char * k, const std::string & v) {
      if (v.empty()) {
        return;
      }
      if (!first) {
        os << ",";
      }
      first = false;
      os << "\"" << k << "\":\"" << json_escape(v) << "\"";
    };
    field("rsi_xml_sha256", rsi_xml_sha256_);
    field("rsi_context", rsi_context_);
    field("rsi_pt1_t1", rsi_pt1_t1_);
    field("rsi_precision", rsi_precision_);
    field("rsi_tool_base", rsi_tool_base_);
    field("rsi_spline_config", rsi_spline_config_);
    field("dispatch_policy", dispatch_policy_);
    field("extrude_scale", extrude_scale_);
    field("speed_adaptive_filter_mode", speed_adaptive_filter_mode_);
    field("speed_adaptive_ema_alpha", speed_adaptive_ema_alpha_);
    field("speed_adaptive_deadband_mm_s", speed_adaptive_deadband_mm_s_);
    field("speed_adaptive_max_v_mm_s", speed_adaptive_max_v_mm_s_);
    field("speed_adaptive_max_v_tool2_mm_s", speed_adaptive_max_v_tool2_mm_s_);
    field("speed_adaptive_rho_tool1", speed_adaptive_rho_tool1_);
    field("speed_adaptive_rho_tool2", speed_adaptive_rho_tool2_);
    field("uniform_rate_tool1_mm_per_s", uniform_rate_tool1_mm_per_s_);
    field("uniform_rate_tool2_mm_per_s", uniform_rate_tool2_mm_per_s_);
    field("npz_name", npz_name_);
    field("specimen_tag", specimen_tag_);
    if (!rsi_extra_json_.empty()) {
      if (!first) {
        os << ",";
      }
      first = false;
      os << "\"extra\":" << rsi_extra_json_;
    }
    os << "}";
    return os.str();
  }

  bool enabled_{true};
  bool test_run_{false};
  std::string rsi_xml_sha256_;
  std::string rsi_context_;
  std::string rsi_pt1_t1_;
  std::string rsi_precision_;
  std::string rsi_tool_base_;
  std::string rsi_spline_config_;
  std::string rsi_extra_json_;
  std::string dispatch_policy_;
  std::string extrude_scale_;
  std::string speed_adaptive_filter_mode_;
  std::string speed_adaptive_ema_alpha_;
  std::string speed_adaptive_deadband_mm_s_;
  std::string speed_adaptive_max_v_mm_s_;
  std::string speed_adaptive_max_v_tool2_mm_s_;
  std::string speed_adaptive_rho_tool1_;
  std::string speed_adaptive_rho_tool2_;
  std::string uniform_rate_tool1_mm_per_s_;
  std::string uniform_rate_tool2_mm_per_s_;
  std::string npz_name_;
  std::string specimen_tag_;
  std::string root_;
  std::string socket_path_;
  std::string run_id_;
  size_t buffer_bytes_{0};
  uint64_t batch_bytes_{0};
  uint64_t rotate_bytes_{0};
  int flush_ms_{100};
  int sync_ms_{1000};
  int shutdown_timeout_ms_{5000};
  bool session_ok_{false};

  runtime_logger::SessionManifest manifest_;
  runtime_logger::Collector collector_;
  rclcpp::Publisher<RuntimeLogHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<RuntimeLogConfig>::SharedPtr config_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  std::signal(SIGPIPE, SIG_IGN);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RuntimeLoggerNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
