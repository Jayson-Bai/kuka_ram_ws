// =============================================================
// 描述：
// 中心节点
// 订阅RSI节点kuka状态消息，订阅打印头状态消息
// 发布gcode_planner处理好的轨迹+事件消息
// 包含实现同步校准
// =============================================================

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include <my_project_interfaces/msg/kuka_status.hpp>
#include <my_project_interfaces/msg/planned_event.hpp>
#include <my_project_interfaces/msg/print_head_status.hpp>
#include <my_project_interfaces/msg/print_timing_plan.hpp>
#include <my_project_interfaces/msg/rsi_heart_beat.hpp>
#include <my_project_interfaces/msg/trajectory_point.hpp>

#include <chrono>
#include <atomic>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <memory>
#include <cmath>
#include <vector>

#include "control_center/npz_loader.hpp"
#include "control_center/queue_manager.hpp"

using std_msgs::msg::String;
using my_project_interfaces::msg::TrajectoryPoint; //TCP轨迹点
using my_project_interfaces::msg::PlannedEvent; //打印事件
using my_project_interfaces::msg::PrintHeadStatus; //打印头状态
using my_project_interfaces::msg::PrintTimingPlan;
using my_project_interfaces::msg::RsiHeartBeat; //RSI心跳
using my_project_interfaces::msg::KukaStatus; //kuka状态

class CenterNode : public rclcpp::Node
{
private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr kuka_raw_sub_;
  rclcpp::Subscription<KukaStatus>::SharedPtr kuka_status_sub_;
  rclcpp::Subscription<RsiHeartBeat>::SharedPtr hb_sub_;
  rclcpp::Subscription<PrintHeadStatus>::SharedPtr printhead_status_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr resync_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr print_test_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr print_test_load_sub_;

  rclcpp::Publisher<TrajectoryPoint>::SharedPtr traj_pub_;
  rclcpp::Publisher<PlannedEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<PrintTimingPlan>::SharedPtr timing_plan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  std::mutex cache_mutex_;
  std::optional<PrintHeadStatus> last_printhead_status_;

  bool kuka_status_raw_{false};
  int plan_qos_depth_{2000};
  int traj_prefill_{1000};
  int traj_low_{500};
  int traj_high_{1500};
  int queue_low_{1000};
  int queue_high_{2000};
  std::optional<uint32_t> last_published_traj_seq_;
  std::optional<uint32_t> last_seq_used_;
  std::optional<uint32_t> final_traj_seq_;
  uint32_t final_seq_heartbeat_count_{0};

  std::atomic<bool> paused_{false};
  std::atomic<bool> resume_publish_baseline_pending_{false};
  std::atomic<bool> aborted_{false};
  std::atomic<bool> auto_abort_sent_{false};
  std::atomic<bool> print_test_mode_active_{false};

  std::unique_ptr<control_center::NpzLoader> npz_loader_;
  std::unique_ptr<control_center::QueueManager> queue_manager_;
  std::mutex queue_mutex_;
  int xyzabc_decimals_{6};
  int e_decimals_{6};

public:
  CenterNode()
  : Node("center_node")
  {
    auto npz_path = declare_parameter<std::string>(
      "npz_path",
      "/home/jayson/kuka_ram_ws/data/output_npz/test.npz");
    auto npz_preload = declare_parameter<int>("npz_preload_chunks", 2);
    queue_low_ = declare_parameter<int>("queue_low", 1000);
    queue_high_ = declare_parameter<int>("queue_high", 2000);
    plan_qos_depth_ = declare_parameter<int>("plan_qos_depth", 2000);
    traj_prefill_ = declare_parameter<int>("traj_prefill", 1000);
    traj_low_ = declare_parameter<int>("traj_low", 500);
    traj_high_ = declare_parameter<int>("traj_high", 1500);
    xyzabc_decimals_ = declare_parameter<int>("xyzabc_decimals", 6);
    e_decimals_ = declare_parameter<int>("e_decimals", 6);

    npz_loader_ = std::make_unique<control_center::NpzLoader>(
      npz_path, static_cast<size_t>(npz_preload));
    if (!npz_loader_->ok()) {
      RCLCPP_ERROR(get_logger(), "NPZ加载器初始化失败：%s", npz_loader_->error().c_str());
    } else {
      RCLCPP_INFO(
        get_logger(), "NPZ加载器就绪：%s (预加载=%ld)",
        npz_path.c_str(), static_cast<long>(npz_preload));
    }
    queue_manager_ = std::make_unique<control_center::QueueManager>(
      static_cast<size_t>(queue_low_), static_cast<size_t>(queue_high_));
    if (npz_loader_->ok()) {
      std::lock_guard<std::mutex> lk(queue_mutex_);
      queue_manager_->fill(*npz_loader_);
    }

    kuka_status_raw_ = declare_parameter<bool>("kuka_status_raw", false);
    auto monitor_qos = rclcpp::QoS(10);
    auto ready_qos = rclcpp::QoS(200).reliable().transient_local();
    auto plan_qos = rclcpp::QoS(plan_qos_depth_).reliable();
    auto event_qos = rclcpp::QoS(plan_qos_depth_).reliable().transient_local();

    //订阅RSI原始KUKA XML
    kuka_raw_sub_ = create_subscription<String>(
      "/kuka/raw_xml",
      monitor_qos,
      [this](std_msgs::msg::String::SharedPtr msg) {
        if (kuka_status_raw_) {
          RCLCPP_DEBUG(get_logger(), "KUKA端原始XML长度=%zu", msg->data.size());
        }
      }
    );

    //订阅KUKA状态（保留话题连接，后续如需再用）
    kuka_status_sub_ = create_subscription<KukaStatus>(
      "kuka/status",
      monitor_qos,
      [](KukaStatus::SharedPtr) {}
    );

    //订阅RSI心跳包
    hb_sub_ = create_subscription<RsiHeartBeat>(
      "/rsi/heartbeat",
      monitor_qos,
      [this](RsiHeartBeat::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> lk(cache_mutex_);
          last_seq_used_ = msg->seq_used;
        }
        check_print_complete(*msg);
        publish_from_queue();
      }
    );

    //订阅打印头状态
    printhead_status_sub_ = create_subscription<PrintHeadStatus>(
      "/printhead/status",
      ready_qos,
      [this](PrintHeadStatus::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(cache_mutex_);
        last_printhead_status_ = *msg;
      }
    );

    //订阅同步请求
    resync_sub_ = create_subscription<std_msgs::msg::UInt32>(
      "/rsi/resync_request",
      monitor_qos,
      [this](std_msgs::msg::UInt32::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> qlk(queue_mutex_);
          if (queue_manager_) {
            queue_manager_->clear();
          }
          if (npz_loader_) {
            npz_loader_->seek(msg->data);
            if (queue_manager_) {
              queue_manager_->fill(*npz_loader_);
            }
          }
          last_published_traj_seq_.reset();
        }
        RCLCPP_WARN(get_logger(), "收到RSI重同步请求，从序号 %u 恢复", msg->data);
      }
    );

    //发布
    traj_pub_ = create_publisher<TrajectoryPoint>("/planned_trajectory", plan_qos);
    event_pub_ = create_publisher<PlannedEvent>("/planned_events", event_qos);
    timing_plan_pub_ = create_publisher<PrintTimingPlan>(
      "/print/timing_plan", rclcpp::QoS(1).reliable().transient_local());
    cmd_pub_ = create_publisher<std_msgs::msg::String>("/system/command", 10);

    //订阅系统命令
    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/system/command",
      rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr msg) {
        on_system_command(msg->data);
      }
    );

    // 测试模式专用：RESET 必须同时清空中心节点和 RSI 节点的旧轨迹。
    print_test_cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/print_test/rsi_command",
      rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr msg) {
        on_print_test_command(msg->data);
      }
    );

    // 测试模式专用：动态加载临时 NPZ。正常打印不发布该话题，默认行为不变。
    print_test_load_sub_ = create_subscription<std_msgs::msg::String>(
      "/print_test/load_npz",
      rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr msg) {
        load_print_test_npz(msg->data);
      }
    );

    publish_timing_plan();
    initial_prefill();

  }

private:
  void publish_timing_plan()
  {
    if (!timing_plan_pub_ || !npz_loader_ || !npz_loader_->ok()) {
      return;
    }
    PrintTimingPlan plan;
    plan.stamp = now();
    plan.planned_total_time_s =
      static_cast<float>(npz_loader_->total_planned_time_s());
    plan.planned_print_motion_time_s =
      static_cast<float>(npz_loader_->planned_print_motion_time_s());
    plan.planned_travel_time_s =
      static_cast<float>(npz_loader_->planned_travel_time_s());
    plan.planned_wait_time_s =
      static_cast<float>(npz_loader_->planned_wait_time_s());
    plan.planned_cut_time_s =
      static_cast<float>(npz_loader_->planned_cut_time_s());
    plan.cut_injected_wait_s =
      static_cast<float>(npz_loader_->cut_injected_wait_s());
    plan.planned_cut_injected_wait_time_s =
      static_cast<float>(npz_loader_->planned_cut_injected_wait_time_s());
    plan.cut_firmware_time_s =
      static_cast<float>(npz_loader_->cut_firmware_time_s());
    plan.planned_cut_firmware_time_s =
      static_cast<float>(npz_loader_->planned_cut_firmware_time_s());
    plan.planned_cut_blocking_wait_time_s =
      static_cast<float>(npz_loader_->planned_cut_blocking_wait_time_s());
    plan.cut_sync_trigger_seqs = npz_loader_->cut_sync_trigger_seqs();
    plan.cut_sync_waits_s = npz_loader_->cut_sync_waits_s();
    plan.planned_cut_count = npz_loader_->planned_cut_count();
    plan.planned_tool_change_count = npz_loader_->planned_tool_change_count();
    plan.planned_unquantified_event_count =
      npz_loader_->planned_unquantified_event_count();
    plan.breakdown_valid = npz_loader_->timing_breakdown_valid();
    plan.valid = npz_loader_->timing_valid();
    timing_plan_pub_->publish(plan);
  }

  void on_print_test_command(const std::string & cmd)
  {
    if (cmd == "RESET") {
      {
        std::lock_guard<std::mutex> lk(queue_mutex_);
        if (queue_manager_) {
          queue_manager_->clear();
        }
        npz_loader_.reset();
        queue_manager_.reset();
        last_published_traj_seq_.reset();
        last_seq_used_.reset();
        final_traj_seq_.reset();
        final_seq_heartbeat_count_ = 0;
        auto_abort_sent_.store(false);
        print_test_mode_active_.store(true);
      }
      paused_.store(false);
      if (timing_plan_pub_) {
        PrintTimingPlan cleared;
        cleared.stamp = now();
        cleared.valid = false;
        cleared.breakdown_valid = false;
        timing_plan_pub_->publish(cleared);
      }
      RCLCPP_INFO(get_logger(), "测试模式RESET：清空中心节点旧NPZ轨迹源");
    }
  }

  void initial_prefill()
  {
    if (!npz_loader_ || !npz_loader_->ok() || !queue_manager_) {
      return;
    }
    std::vector<PlannedEvent> events;
    std::vector<TrajectoryPoint> trajs;
    {
      std::lock_guard<std::mutex> lk(queue_mutex_);
      queue_manager_->fill(*npz_loader_);
      collect_events(events);
      TrajectoryPoint tp;
      while (trajs.size() < static_cast<size_t>(traj_prefill_) &&
        queue_manager_->pop_next_traj(tp))
      {
        remember_if_final_traj_locked(tp.seq);
        trajs.push_back(tp);
      }
    }

    publish_events(events);
    for (auto & tp : trajs) {
      apply_precision(tp);
      tp.stamp = now();
      traj_pub_->publish(tp);
      last_published_traj_seq_ = tp.seq;
      RCLCPP_DEBUG(get_logger(), "预填充轨迹 序号=%u 工具=%d", tp.seq, tp.tool_id);
    }
  }

  void load_print_test_npz(const std::string & path)
  {
    if (path.empty()) {
      RCLCPP_WARN(get_logger(), "测试模式动态加载 NPZ 失败：路径为空");
      return;
    }
    if (aborted_.load()) {
      RCLCPP_WARN(get_logger(), "测试模式动态加载 NPZ 被拒绝：系统已 ABORT");
      return;
    }

    auto next_loader = std::make_unique<control_center::NpzLoader>(path, 2);
    if (!next_loader->ok()) {
      RCLCPP_ERROR(
        get_logger(), "测试模式动态加载 NPZ 失败：%s (%s)",
        path.c_str(), next_loader->error().c_str());
      return;
    }

    {
      std::lock_guard<std::mutex> lk(queue_mutex_);
      npz_loader_ = std::move(next_loader);
      queue_manager_ = std::make_unique<control_center::QueueManager>(
        static_cast<size_t>(queue_low_), static_cast<size_t>(queue_high_));
      queue_manager_->fill(*npz_loader_);
      last_published_traj_seq_.reset();
      final_traj_seq_.reset();
      final_seq_heartbeat_count_ = 0;
      auto_abort_sent_.store(false);
      print_test_mode_active_.store(true);
    }
    paused_.store(false);
    RCLCPP_INFO(get_logger(), "测试模式动态加载 NPZ：%s", path.c_str());
    publish_timing_plan();
    initial_prefill();
  }

  void publish_from_queue()
  {
    if (!npz_loader_ || !npz_loader_->ok() || !queue_manager_) {
      return;
    }
    // PAUSE 或 ABORT 时不再发布新轨迹
    if (paused_.load() || aborted_.load()) {
      return;
    }

    bool ready_for_motion = false;
    {
      std::lock_guard<std::mutex> lk(cache_mutex_);
      if (last_printhead_status_) {
        ready_for_motion = last_printhead_status_->ready_for_motion;
      }
    }

    std::optional<TrajectoryPoint> tp_to_pub;
    std::optional<uint32_t> backlog_to_report;
    std::vector<PlannedEvent> events;

    {
      std::lock_guard<std::mutex> lk(queue_mutex_);
      queue_manager_->fill(*npz_loader_);
      collect_events(events);
      uint32_t next_traj_seq = 0;
      bool has_traj = queue_manager_->peek_next_traj_seq(next_traj_seq);
      if (has_traj && ready_for_motion) {
        uint32_t seq_used = last_seq_used_.value_or(0);
        uint32_t published_seq = last_published_traj_seq_.value_or(seq_used);
        uint32_t backlog = published_seq >= seq_used ? (published_seq - seq_used) : 0;
        backlog_to_report = backlog;
        TrajectoryPoint tp;
        if (queue_manager_->pop_next_traj(tp)) {
          while (resume_publish_baseline_pending_.load() &&
            last_seq_used_ && tp.seq <= *last_seq_used_ &&
            queue_manager_->pop_next_traj(tp)) {}
          if (!(resume_publish_baseline_pending_.load() &&
            last_seq_used_ && tp.seq <= *last_seq_used_)) {
            resume_publish_baseline_pending_.store(false);
            tp_to_pub = tp;
            remember_if_final_traj_locked(tp.seq);
          }
        }
      }
    }

    publish_events(events);

    if (backlog_to_report) {
      if (*backlog_to_report < static_cast<uint32_t>(traj_low_)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "轨迹积压过低：%u (<%d)",
          *backlog_to_report,
          traj_low_);
      } else if (*backlog_to_report > static_cast<uint32_t>(traj_high_)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "轨迹积压过高：%u (>%d)",
          *backlog_to_report,
          traj_high_);
      }
    }

    if (tp_to_pub) {
      apply_precision(*tp_to_pub);
      tp_to_pub->stamp = now();
      traj_pub_->publish(*tp_to_pub);
      last_published_traj_seq_ = tp_to_pub->seq;
      RCLCPP_DEBUG(get_logger(), "发布轨迹 序号=%u 工具=%d", tp_to_pub->seq, tp_to_pub->tool_id);
    }
  }


  void remember_if_final_traj_locked(uint32_t seq)
  {
    uint32_t ignored = 0;
    const bool has_more_queued_traj = queue_manager_ && queue_manager_->peek_next_traj_seq(ignored);
    const bool has_more_loader_rows = npz_loader_ && npz_loader_->has_next();
    if (!has_more_queued_traj && !has_more_loader_rows) {
      final_traj_seq_ = seq;
      final_seq_heartbeat_count_ = 0;
      auto_abort_sent_.store(false);
      RCLCPP_INFO(get_logger(), "已发布最终轨迹序号=%u，等待RSI执行完成后自动停止", seq);
    }
  }

  void check_print_complete(const RsiHeartBeat & msg)
  {
    if (print_test_mode_active_.load() || paused_.load()) {
      return;
    }
    std::optional<uint32_t> final_seq;
    {
      std::lock_guard<std::mutex> lk(queue_mutex_);
      final_seq = final_traj_seq_;
      if (!final_seq || msg.seq_used != *final_seq || auto_abort_sent_.load()) {
        if (final_seq && msg.seq_used != *final_seq) {
          final_seq_heartbeat_count_ = 0;
        }
        return;
      }
      ++final_seq_heartbeat_count_;
      if (final_seq_heartbeat_count_ < 2) {
        return;
      }
      auto_abort_sent_.store(true);
    }
    publish_system_command("ABORT");
    RCLCPP_WARN(get_logger(), "RSI已确认最终轨迹序号=%u，自动触发ABORT收尾", msg.seq_used);
  }

  void publish_system_command(const std::string & cmd)
  {
    if (!cmd_pub_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = cmd;
    cmd_pub_->publish(msg);
  }

  void apply_precision(TrajectoryPoint & tp)
  {
    const double xyz_scale = std::pow(10.0, xyzabc_decimals_);
    const double e_scale = std::pow(10.0, e_decimals_);
    auto round_n = [](double v, double scale) {
        return std::round(v * scale) / scale;
      };
    tp.x = round_n(tp.x, xyz_scale);
    tp.y = round_n(tp.y, xyz_scale);
    tp.z = round_n(tp.z, xyz_scale);
    tp.a = round_n(tp.a, xyz_scale);
    tp.b = round_n(tp.b, xyz_scale);
    tp.c = round_n(tp.c, xyz_scale);
    tp.e = round_n(tp.e, e_scale);
  }

  void collect_events(std::vector<PlannedEvent> & events)
  {
    PlannedEvent ev;
    while (queue_manager_->pop_next_event(ev)) {
      events.push_back(ev);
    }
  }

  void publish_events(std::vector<PlannedEvent> & events)
  {
    if (events.empty()) {
      return;
    }
    if (events.size() > static_cast<size_t>(plan_qos_depth_)) {
      RCLCPP_WARN(
        get_logger(),
        "计划事件数量超过QoS深度 (%zu > %d)，消息可能丢失",
        events.size(), plan_qos_depth_);
    }
    for (auto & ev : events) {
      ev.stamp = now();
      event_pub_->publish(ev);
      RCLCPP_DEBUG(
        get_logger(), "发布事件 序号=%u 类型=%s 内容=%s",
        ev.trigger_seq,
        ev.event_type.c_str(),
        ev.payload.c_str());
    }
  }

  void on_system_command(const std::string & cmd)
  {
    if (cmd == "REQUEST_PAUSE") {
      paused_.store(true);
      RCLCPP_INFO(get_logger(), "center_node收到REQUEST_PAUSE，立即停止发布并保留队列");
    } else if (cmd == "PAUSE_READY") {
      paused_.store(true);
      RCLCPP_INFO(get_logger(), "center_node收到PAUSE_READY命令，暂停轨迹发布");
    } else if (cmd == "MATERIAL_CHANGE_PAUSE") {
      paused_.store(true);
      RCLCPP_INFO(get_logger(), "center_node收到MATERIAL_CHANGE_PAUSE命令，暂停轨迹发布并保留队列");
    } else if (cmd == "TOOL_HEAD_FAULT_PAUSE") {
      paused_.store(true);
      RCLCPP_WARN(get_logger(), "center_node收到TOOL_HEAD_FAULT_PAUSE命令，暂停轨迹发布并保留队列");
    } else if (cmd == "PAUSE") {
      paused_.store(true);
      RCLCPP_INFO(get_logger(), "center_node收到PAUSE命令，暂停轨迹发布");
    } else if (cmd == "RESUME") {
      resume_publish_baseline_pending_.store(true);
      paused_.store(false);
      RCLCPP_INFO(get_logger(), "center_node收到RESUME命令，恢复轨迹发布");
    } else if (cmd == "ABORT") {
      aborted_.store(true);
      print_test_mode_active_.store(false);
      paused_.store(true);
      {
        std::lock_guard<std::mutex> lk(queue_mutex_);
        if (queue_manager_) {
          queue_manager_->clear();
        }
        last_published_traj_seq_.reset();
        final_traj_seq_.reset();
        final_seq_heartbeat_count_ = 0;
        auto_abort_sent_.store(false);
      }
      RCLCPP_WARN(get_logger(), "center_node收到ABORT命令，清空队列并停止发布");
    }
  }

};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CenterNode>());
  rclcpp::shutdown();
  return 0;
}
