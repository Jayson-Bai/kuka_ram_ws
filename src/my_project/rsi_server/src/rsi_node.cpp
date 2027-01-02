// =============================================================
// 描述：
// RSI通信节点，以太网UDP协议
// 订阅中心节点发布的轨迹与事件消息，订阅打印头状态消息
// 发布KUKA端通过RSI发来的xml包中的消息
// 包含状态机等待逻辑
// =============================================================

#include <rclcpp/rclcpp.hpp>
//自定义消息头
#include <my_project_interfaces/msg/trajectory_point.hpp>
#include <my_project_interfaces/msg/planned_event.hpp>
#include <my_project_interfaces/msg/print_head_status.hpp>
#include <my_project_interfaces/msg/runtime_log_config.hpp>
#include <my_project_interfaces/msg/rsi_heart_beat.hpp>
#include <my_project_interfaces/msg/kuka_status.hpp>
//标准消息头
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
//socket相关头
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>
#include <poll.h>
#include <sys/uio.h>
#include <time.h>
//并发/容器
#include <atomic>
#include <cmath>
#include <cctype>
#include <csignal>
#include <cstring>
#include <limits>
#include <mutex>
#include <random>
#include <regex>
#include <string>
#include <thread>
#include <optional>
#include <deque>
#include <sstream>
#include <unordered_set>

//runtime logging 旁路（UART 同管线）
#include <runtime_logging_core/bounded_ring.hpp>
#include <runtime_logging_core/capture_record.hpp>
#include <runtime_logging_core/ipc_client.hpp>
#include <runtime_logging_core/log_shutdown.hpp>
#include <runtime_logging_core/producer_status.hpp>
#include <runtime_logging_core/rsi_telemetry.hpp>
#include <runtime_logging_core/whitelist.hpp>

#include "rsi_server/startup_preheat.hpp"


//自定义消息接口
using my_project_interfaces::msg::TrajectoryPoint; //TCP轨迹点
using my_project_interfaces::msg::PlannedEvent; //打印事件
using my_project_interfaces::msg::PrintHeadStatus; //打印头状态
using my_project_interfaces::msg::RuntimeLogConfig;
using my_project_interfaces::msg::RsiHeartBeat; //RSI心跳
using my_project_interfaces::msg::KukaStatus; //KUKA状态

namespace
{

constexpr uint32_t kSyntheticPauseEventSeqBase = 0xF0000000u;

std::string make_producer_epoch()
{
  std::random_device rd;
  std::ostringstream os;
  os << std::hex << rd() << rd();
  return os.str();
}

}  // namespace


class RSINode : public rclcpp::Node
{
private:
  enum class State {
    RUN, WAIT, PAUSE, PAUSE_ARMED, PAUSE_SETTLE,
    PAUSE_RESIN_LIFT_RETRACT, PAUSE_RESIN_PRIME, PAUSE_FIBER_CUT,
    PAUSE_HOLD, PAUSE_MATERIAL_CHANGE, PAUSE_RETURN, PAUSE_EXTRUDE_REALIGN, ABORT,
    PAUSE_TOOL_HEAD_FAULT};

  //订阅
  rclcpp::Subscription<TrajectoryPoint>::SharedPtr traj_sub_; //轨迹点
  rclcpp::Subscription<PlannedEvent>::SharedPtr event_sub_; //事件
  rclcpp::Subscription<PrintHeadStatus>::SharedPtr status_sub_; //打印头状态
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_; //系统命令
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr print_test_cmd_sub_; //测试模式命令
  //发布
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr kuka_pub_;  //收到kuka xml
  rclcpp::Publisher<KukaStatus>::SharedPtr kuka_status_pub_;  //解析后的KUKA状态
  rclcpp::Publisher<RsiHeartBeat>::SharedPtr heartbeat_pub_;  //RSI心跳
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr resync_pub_; //请求中心节点同步
  rclcpp::Publisher<PlannedEvent>::SharedPtr triggered_event_pub_; //转发给UART的事件
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sent_xml_pub_; //发出的RSI XML
  rclcpp::Publisher<TrajectoryPoint>::SharedPtr current_correction_pub_; //当前RSI修正量
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr system_cmd_pub_; //暂停流程状态回报

  //数据缓存
  //互斥锁
  std::mutex traj_mutex_;
  std::mutex event_mutex_;
  //队列
  std::deque<TrajectoryPoint> traj_queue_;
  std::deque<PlannedEvent> event_queue_;
  std::unordered_set<uint32_t> event_seq_seen_;
  //用于等待时发送的上一帧轨迹点
  std::optional<TrajectoryPoint> last_sent_;
  //UART状态(用于WAIT解除绑定)
  struct ReadyAck
  {
    bool ready_for_motion{false};
    uint32_t ready_event_seq{0};
    std::string ready_event_type;
  };
  std::mutex ready_mutex_;
  ReadyAck ready_ack_;

  uint32_t next_seq_{0};
  bool resync_sent_{false};
  rclcpp::Time last_resync_time_;

  //状态机
  std::atomic<State> state_{State::WAIT}; //默认状态
  std::atomic<State> pre_pause_state_{State::WAIT}; //暂停前的状态，用于RESUME恢复
  std::optional<PlannedEvent> current_wait_;//当前事件
  std::atomic<bool> pause_request_active_{false};
  std::atomic<bool> pause_anchor_pending_{false};
  std::atomic<bool> tool_head_fault_resume_pending_{false};
  bool startup_preheat_checked_{false};
  bool first_traj_sent_{false};
  uint32_t startup_gather_cycles_{0};
  std::optional<uint32_t> startup_preheat_resume_seq_;
  std::deque<rsi_server::StartupPreheatStep> startup_preheat_queue_;
  TrajectoryPoint pause_anchor_;
  bool pause_anchor_valid_{false};
  int pause_settle_remaining_{0};
  int pause_lift_remaining_{0};
  int pause_retract_remaining_{0};
  int pause_prime_remaining_{0};
  int pause_settle_wait_remaining_{0};
  int pause_return_remaining_{0};
  int pause_realign_remaining_{0};
  int pause_cut_stage_{0};
  int pause_cut_stage_remaining_{0};
  int pause_cut_sync_target_{0};
  uint32_t pause_event_seq_{kSyntheticPauseEventSeqBase};
  double pause_e_offset_{0.0};
  int32_t pause_e_offset_tool_{0};
  uint32_t pause_e_offset_path_id_{0};
  bool pause_e_offset_active_{false};
  std::string material_change_payload_;
  double resin_retract_length_mm_{15.0};
  double resin_retract_speed_mm_s_{30.0};
  double resin_prime_length_mm_{18.0};
  double resin_prime_speed_mm_s_{15.0};
  double prime_settle_s_{0.5};
  double cut_lift_mm_{20.0};
  double cut_retract_ratio_{0.5};
  double cut_retract_delay_s_{0.5};
  double cut_travel_delay_s_{1.0};
  double default_feed_mm_s_{10.0};
  double pause_safe_lift_mm_{20.0};
  double pause_lift_speed_mm_s_{10.0};
  double pause_retract_mm_{2.0};
  double pause_retract_speed_mm_s_{2.0};
  double pause_lift_step_mm_{0.0};
  double pause_retract_step_mm_{0.0};

  //ABORT Z轴抬升
  double abort_lift_mm_{100.0}; //抬升距离(mm)
  double abort_lift_speed_mm_s_{10.0}; //抬升速度(mm/s)
  double abort_step_mm_{0.0}; //每帧抬升步长(mm)，在构造函数中计算
  std::atomic<int> abort_lift_remaining_{0}; //剩余抬升帧数

  //UDP
  std::string sen_type_;
  int decimal_precision_;
  std::string local_ip_;
  uint16_t local_port_;
  int sockfd_{-1}; //socket文件描述符
  std::atomic<bool> run_udp_{false}; //控制循环的原子开关
  std::thread udp_thread_;
  std::optional<uint32_t> last_event_seq_triggered_;
  bool fast_first_reply_{true};
  bool first_udp_reply_sent_{false};
  bool prev_hb_cmd_valid_{false};
  double prev_hb_cmd_x_{0.0};
  double prev_hb_cmd_y_{0.0};
  double prev_hb_cmd_z_{0.0};
  std::atomic<bool> prev_hb_cmd_reset_pending_{false};

  // ---- RSI telemetry (side-channel logging, mirrors uart_node) ----
  bool runtime_log_enabled_{false};
  std::string runtime_log_socket_;
  std::string run_id_;
  std::string producer_id_{"rsi_node"};
  std::string producer_epoch_;
  uint64_t rsi_rx_index_{0};
  std::atomic<uint64_t> rsi_record_seq_{0};
  std::atomic<bool> rsi_relay_running_{false};
  std::thread rsi_relay_thread_;
  std::unique_ptr<runtime_logging::RsiTelemetryRing> rsi_ring_;
  std::atomic<uint64_t> rsi_dropped_{0};
  runtime_logging::IpcClient rsi_ipc_;
  std::mutex rsi_ipc_mutex_;
  std::atomic<uint64_t> rsi_records_sent_{0};
  uint64_t first_rsi_record_seq_{0};
  int shutdown_drain_ms_{runtime_logging::kDefaultShutdownDrainMs};
  std::atomic<bool> runtime_log_ready_{false};
  rclcpp::Subscription<RuntimeLogConfig>::SharedPtr runtime_log_config_sub_;

public:
  RSINode()
  : Node("rsi_node")
  {
    sen_type_ = declare_parameter<std::string>("sen_type", "PythonDemo");  //与kuka的xml文件中规定一致
    decimal_precision_ = declare_parameter<int>("decimal_precision", 4);  //收发数据小数点位数，需在rsi上下文同步修改
    local_ip_ = declare_parameter<std::string>("local_ip", "192.168.1.1");  //ip
    local_port_ = declare_parameter<int>("local_port", 49152);  //端口
    abort_lift_mm_ = declare_parameter<double>("abort_lift_mm", 100.0);  //ABORT抬升距离(mm)
    abort_lift_speed_mm_s_ = declare_parameter<double>("abort_lift_speed_mm_s", 10.0);  //ABORT抬升速度(mm/s)
    pause_safe_lift_mm_ = declare_parameter<double>("pause_safe_lift_mm", 20.0);
    pause_lift_speed_mm_s_ = declare_parameter<double>("pause_lift_speed_mm_s", 10.0);
    pause_retract_mm_ = declare_parameter<double>("pause_retract_mm", 2.0);
    pause_retract_speed_mm_s_ = declare_parameter<double>("pause_retract_speed_mm_s", 2.0);
    resin_retract_length_mm_ = declare_parameter<double>("resin_retract_length_mm", 15.0);
    resin_retract_speed_mm_s_ = declare_parameter<double>("resin_retract_speed_mm_s", 30.0);
    resin_prime_length_mm_ = declare_parameter<double>("resin_prime_length_mm", 18.0);
    resin_prime_speed_mm_s_ = declare_parameter<double>("resin_prime_speed_mm_s", 15.0);
    prime_settle_s_ = declare_parameter<double>("prime_settle_s", 0.5);
    cut_lift_mm_ = declare_parameter<double>("cut_lift_mm", 20.0);
    cut_retract_ratio_ = std::max(0.0, declare_parameter<double>("cut_retract_ratio", 0.5));
    cut_retract_delay_s_ = declare_parameter<double>("cut_retract_delay_s", 0.5);
    cut_travel_delay_s_ = declare_parameter<double>("cut_travel_delay_s", 1.0);
    default_feed_mm_s_ = declare_parameter<double>("default_feed_mm_s", 10.0);
    fast_first_reply_ = declare_parameter<bool>("fast_first_reply", true);  //仅首个KUKA包快速回包，不推进挤出链路

    // ---- RSI telemetry parameters ----
    runtime_log_enabled_ = declare_parameter<bool>("runtime_log_enabled", false);
    run_id_ = declare_parameter<std::string>("run_id", "");
    producer_epoch_ = make_producer_epoch();
    runtime_log_socket_ = declare_parameter<std::string>("runtime_log_socket", "");
    shutdown_drain_ms_ = declare_parameter<int>(
      "runtime_log_shutdown_timeout_ms",
      runtime_logging::kDefaultShutdownDrainMs);
    const auto ring_capacity = declare_parameter<int>(
      "runtime_log_ring_capacity", 8192);
    rsi_ring_ = std::make_unique<runtime_logging::RsiTelemetryRing>(
      static_cast<size_t>(ring_capacity));
    if (runtime_log_socket_.empty()) {
      if (runtime_log_enabled_) {
        runtime_log_config_sub_ = create_subscription<RuntimeLogConfig>(
          "/runtime/log_config",
          rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
          [this](RuntimeLogConfig::SharedPtr msg) {
            if (runtime_log_ready_.load(std::memory_order_acquire) ||
            !msg->enabled || msg->socket_path.empty())
            {
              return;
            }
            run_id_ = msg->run_id;
            runtime_log_socket_ = msg->socket_path;
            runtime_log_ready_.store(true, std::memory_order_release);
            RCLCPP_INFO(
              get_logger(), "runtime log config received: run_id=%s socket=%s",
              run_id_.c_str(), runtime_log_socket_.c_str());
          });
      }
    } else {
      if (run_id_.empty()) {
        run_id_ = "rsi_" + producer_epoch_;
      }
      runtime_log_ready_.store(true, std::memory_order_release);
    }
    if (runtime_log_enabled_) {
      rsi_relay_running_.store(true);
      rsi_relay_thread_ = std::thread(&RSINode::rsi_relay_loop, this);
      RCLCPP_INFO(
        get_logger(), "RSI telemetry logging enabled, socket=%s",
        runtime_log_socket_.empty() ? "<waiting for logger broadcast>" :
        runtime_log_socket_.c_str());
    }

    // 计算每帧(4ms)的Z轴抬升步长
    constexpr double RSI_PERIOD_S = 0.004; // 4ms
    abort_step_mm_ = abort_lift_speed_mm_s_ * RSI_PERIOD_S;
    pause_lift_step_mm_ = pause_lift_speed_mm_s_ * RSI_PERIOD_S;
    pause_retract_step_mm_ = pause_retract_speed_mm_s_ * RSI_PERIOD_S;

    last_sent_ = TrajectoryPoint();//全0，不进入队列，不影响对齐

    auto traj_qos = rclcpp::QoS(2000).reliable();//轨迹队列长度2000 = 收到消息的最多缓存条数 reliable协议保证丢包时顺序
    auto event_qos = rclcpp::QoS(200).reliable().transient_local();//事件队列长度200，允许迟到订阅接收历史事件
    auto ready_qos = rclcpp::QoS(200).reliable().transient_local();//打印头ready状态需要持久化，避免启动竞态

    //订阅中心节点轨迹消息
    traj_sub_ = create_subscription<TrajectoryPoint>(
      "/planned_trajectory", //话题名
      traj_qos,
      [this](TrajectoryPoint::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lock(traj_mutex_); //加锁保护共享数据，防止UDP线程同时读取
        traj_queue_.push_back(*msg); //消息内容拷贝入队尾
      } //lamda回调函数
    );

    //订阅中心节点事件消息
    event_sub_ = create_subscription<PlannedEvent>(
      "/planned_events",
      event_qos,
      [this](PlannedEvent::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lk(event_mutex_);
        event_queue_.push_back(*msg);
        event_seq_seen_.insert(msg->trigger_seq);
      }
    );

    //订阅UART状态
    status_sub_ = create_subscription<PrintHeadStatus>(
      "/printhead/status",
      ready_qos,
      [this](PrintHeadStatus::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lk(ready_mutex_);
        ready_ack_.ready_for_motion = msg->ready_for_motion;
        ready_ack_.ready_event_seq = msg->ready_event_seq;
        ready_ack_.ready_event_type = msg->ready_event_type;
      }
    );

    //订阅系统命令
    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/system/command",
      rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr msg)
      {
        on_system_command(msg->data);
      }
    );

    // 测试模式专用命令。正常打印不发布该话题，默认行为不变。
    print_test_cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/print_test/rsi_command",
      rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr msg)
      {
        on_print_test_command(msg->data);
      }
    );

    //发布kuka原始消息
    kuka_pub_ = create_publisher<std_msgs::msg::String>("/kuka/raw_xml", 10);
    kuka_status_pub_ = create_publisher<KukaStatus>("/kuka/status", 10);

    //发布RSI心跳
    heartbeat_pub_ = create_publisher<RsiHeartBeat>("/rsi/heartbeat", 10);

    //发布同步请求标志
    resync_pub_ = create_publisher<std_msgs::msg::UInt32>("/rsi/resync_request", 10);

    //发布触发事件给UART
    triggered_event_pub_ = create_publisher<PlannedEvent>("/rsi/triggered_event", 10);

    //发布发出的XML给UI日志
    sent_xml_pub_ = create_publisher<std_msgs::msg::String>("/rsi/sent_xml", 10);

    //发布当前 RSI 修正量，供测试模式生成下一段临时 NPZ。
    current_correction_pub_ = create_publisher<TrajectoryPoint>("/rsi/current_correction", 10);
    system_cmd_pub_ = create_publisher<std_msgs::msg::String>("/system/command", 10);

    //打开UDP
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0); //ipv4 udp套接字
    if (sockfd_ < 0) {
      RCLCPP_FATAL(get_logger(), "创建套接字失败。");
      throw std::runtime_error("socket");
    }
    int reuse = 1;
    setsockopt(sockfd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    timeval rcv_tv{};
    rcv_tv.tv_sec = 0;
    rcv_tv.tv_usec = 100000;
    setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(local_port_);
    inet_pton(AF_INET, local_ip_.c_str(), &local.sin_addr); //字符串IP转为二进制
    if (bind(sockfd_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) { //绑定到本地IP+端口开始监听
      RCLCPP_FATAL(get_logger(), "绑定失败 %s:%d", local_ip_.c_str(), local_port_);
      throw std::runtime_error("bind");
    }

    //启动UDP循环 独立线程
    run_udp_.store(true);
    udp_thread_ = std::thread(&RSINode::udp_loop, this);
  }

  ~RSINode() override
  {
    run_udp_.store(false);
    if (sockfd_ >= 0) {close(sockfd_);}
    if (udp_thread_.joinable()) {udp_thread_.join();}
    if (rsi_relay_running_.load()) {
      rsi_relay_running_.store(false);
      if (rsi_relay_thread_.joinable()) {rsi_relay_thread_.join();}
      std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
      rsi_ipc_.close();
    }
  }

private:
  void udp_loop()//核心循环，节拍 = kuka包
  {
    constexpr size_t BUF_SIZE = 4096;
    char buf[BUF_SIZE];
    sockaddr_in remote{};
    socklen_t remote_len = sizeof(remote);

    while (rclcpp::ok() && run_udp_.load()) { //循环条件：ROS运行且run_udp_ = true
      // 阻塞接收UDP；用 recvmsg 显式识别 MSG_TRUNC
      iovec iov{};
      iov.iov_base = buf;
      iov.iov_len = BUF_SIZE - 1;
      msghdr mh{};
      mh.msg_name = &remote;
      mh.msg_namelen = sizeof(remote);
      mh.msg_iov = &iov;
      mh.msg_iovlen = 1;

      const ssize_t n = recvmsg(sockfd_, &mh, 0);
      if (n <= 0) {continue;}
      remote_len = mh.msg_namelen;
      buf[n] = '\0';
      std::string recv_str(buf, static_cast<size_t>(n)); //数据转字符串

      const bool have_frame = runtime_log_enabled_;
      if (fast_first_reply_ && !first_udp_reply_sent_) {
        const uint64_t rx_mono_ns = have_frame ? runtime_logging::clock_monotonic_ns() : 0;
        std::string ipoc = extract_ipoc(recv_str);
        TrajectoryPoint to_send = *last_sent_;
        std::string reply = build_reply(ipoc, to_send);
        errno = 0;
        const ssize_t sent = sendto(
          sockfd_, reply.c_str(), reply.size(), 0,
          reinterpret_cast<const sockaddr *>(&remote), remote_len);
        const int send_err = sent < 0 ? errno : 0;
        first_udp_reply_sent_ = true;
        if (have_frame) {
          runtime_logging::RsiTelemetryFrame frame;
          frame.rx_index = ++rsi_rx_index_;
          frame.rx_mono_ns = rx_mono_ns;
          frame.rx_len = static_cast<uint32_t>(n);
          frame.rx_truncated = (mh.msg_flags & MSG_TRUNC) != 0;
          std::memcpy(
            frame.rx.data(), buf,
            std::min<size_t>(n, frame.rx.size()));
          frame.startup_fast_reply = true;
          frame.state = static_cast<uint8_t>(state_.load());
          fill_frame_cmd(frame, to_send, false);
          std::strncpy(
            frame.ipoc_raw, ipoc.c_str(),
            runtime_logging::RsiTelemetryFrame::kMaxIpocLen);
          frame.ipoc_valid = !ipoc.empty() && ipoc != "0";
          frame.tx_mono_ns = runtime_logging::clock_monotonic_ns();
          frame.send_errno = send_err;
          frame.send_ok = sent == static_cast<ssize_t>(reply.size());
          frame.tx_len = sent > 0 ? static_cast<uint32_t>(sent) : 0;
          std::memcpy(
            frame.tx.data(), reply.c_str(),
            std::min(reply.size(), frame.tx.size()));
          if (!rsi_ring_->try_push(std::move(frame))) {
            rsi_dropped_.fetch_add(1, std::memory_order_relaxed);
          }
        }
        continue;
      }
      first_udp_reply_sent_ = true;

      runtime_logging::RsiTelemetryFrame frame;
      if (have_frame) {
        frame.rx_index = ++rsi_rx_index_;
        frame.rx_mono_ns = runtime_logging::clock_monotonic_ns();
        frame.rx_len = static_cast<uint32_t>(n);
        frame.rx_truncated = (mh.msg_flags & MSG_TRUNC) != 0;
        std::memcpy(
          frame.rx.data(), buf,
          std::min<size_t>(n, frame.rx.size()));
      }

      //发布原始xml 字符串消息
      std_msgs::msg::String raw_msg;
      raw_msg.data = recv_str;
      kuka_pub_->publish(raw_msg);

      //解析KUKA位姿（XYZABC）
      auto kuka_pose = parse_kuka_xyzabc(recv_str);
      if (kuka_pose) {
        KukaStatus status;
        status.stamp = now();
        status.x = kuka_pose->x;
        status.y = kuka_pose->y;
        status.z = kuka_pose->z;
        status.a = kuka_pose->a;
        status.b = kuka_pose->b;
        status.c = kuka_pose->c;
        kuka_status_pub_->publish(status);
      }

      //解IPOC
      std::string ipoc = extract_ipoc(recv_str);

      //********默认发送上一帧********
      TrajectoryPoint to_send = *last_sent_;

      // Record whether trajectory advances this cycle for seq_valid.
      const uint32_t next_seq_before = next_seq_;

      // 读取当前状态（atomic）
      State current_state = state_.load();

      //状态机 严格对齐seq
      if (current_state == State::RUN || current_state == State::PAUSE_ARMED) {
        const bool capture_after_send = pause_anchor_pending_.load() && static_cast<bool>(last_sent_);
        bool startup_hold_traj = false;
        if (!capture_after_send && advance_startup_preheat(startup_hold_traj)) {
          // 启动预热阶段优先执行：先关双风扇 -> 并行下发加热并等待达温 -> 再开风扇
        } else if (!capture_after_send && should_enter_wait(next_seq_)) {
          current_wait_ = pop_next_event();
          if (current_wait_) {
            if (current_wait_->event_type == "extrude_reset") {
              clear_pause_extrude_offset();
            }
            triggered_event_pub_->publish(*current_wait_);
            last_event_seq_triggered_ = current_wait_->trigger_seq;
            if (current_wait_->event_type == "pause_material_change") {
              material_change_payload_ = current_wait_->payload;
              pause_request_active_.store(false);
              pause_anchor_pending_.store(false);
              pause_anchor_valid_ = false;
              current_wait_.reset();
              state_.store(State::PAUSE_MATERIAL_CHANGE);
              publish_system_command("MATERIAL_CHANGE_PAUSE");
              RCLCPP_INFO(
                get_logger(),
                "RSI触发换料暂停 pause_material_change (payload=%s, seq=%u)，等待换料后RESUME",
                material_change_payload_.c_str(),
                last_event_seq_triggered_.value_or(0));
            } else if (is_nonblocking_event(*current_wait_)) {
              current_wait_.reset();
            } else {
              state_.store(State::WAIT);
            }
          }
          // blocking event keeps last_sent_; nonblocking event continues below
        }
        if (!current_wait_) {
          if (state_.load() != State::PAUSE_MATERIAL_CHANGE && !startup_hold_traj) {
            while (auto tp = pop_next_traj()) {
              if (!first_traj_sent_ && tp->seq > next_seq_ &&
                !has_event_between(next_seq_, tp->seq))
              {
                // 首包对齐：允许从第一条轨迹的序号起步
                next_seq_ = tp->seq;
              }
              if (tp->seq < next_seq_) { //队头比期望慢
                continue; // 旧数据直接丢弃，保持last_sent_
              }
              if (tp->seq == next_seq_) {//正常对齐情况
                to_send = *tp;
                apply_pause_extrude_offset(to_send);
                last_sent_ = to_send;
                first_traj_sent_ = true;
                ++next_seq_;
                resync_sent_ = false;
              } else { //队头比期望快
                if ((last_event_seq_triggered_ && *last_event_seq_triggered_ == next_seq_) ||
                  has_event_between(next_seq_, tp->seq) ||
                  is_event_seq(next_seq_))
                {
                  // 序号缺口被事件占用，允许跳过
                  next_seq_ = tp->seq;
                  to_send = *tp;
                  apply_pause_extrude_offset(to_send);
                  last_sent_ = to_send;
                  first_traj_sent_ = true;
                  ++next_seq_;
                  resync_sent_ = false;
                } else {
                  RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    2000,
                    "RSI节点收发顺序错误：期望 %u，实际 %u，正在重发上一帧",
                    next_seq_,
                    tp->seq);
                  // 清理队列缓存准备重新同步
                  {
                    std::lock_guard<std::mutex> lk(traj_mutex_);
                    traj_queue_.clear();
                  }
                  //触发 resync 请求
                  auto nowt = now();
                  if (!resync_sent_ || (nowt - last_resync_time_).seconds() > 0.1) { //限流
                    std_msgs::msg::UInt32 req;
                    req.data = next_seq_; //从next_seq_开始重播
                    resync_pub_->publish(req);
                    resync_sent_ = true;
                    last_resync_time_ = nowt;
                  }
                }
              }
              break; //每个心跳只处理一条
            }
          }
          //队列空则继续last_sent_
        }
        if (capture_after_send && state_.load() != State::PAUSE_MATERIAL_CHANGE) {
          capture_pause_anchor(to_send);
        }
      } else if (current_state == State::WAIT) {
        if (is_wait_cleared()) { // UART当前事件就绪后解除等待
          state_.store(pause_request_active_.load() ? State::PAUSE_ARMED : State::RUN);
          current_wait_.reset();
        }
        // WAIT期间始终重发 last_sent_
      } else if (current_state == State::PAUSE) {
        // PAUSE期间始终重发 last_sent_（冻结帧），保持KUKA存活
      } else if (current_state == State::PAUSE_SETTLE) {
        if (pause_settle_remaining_ > 0) {
          --pause_settle_remaining_;
        } else if (pause_anchor_.tool_id == 1) {
          begin_fiber_pause_cut();
        } else {
          begin_resin_pause_motion();
        }
      } else if (current_state == State::PAUSE_RESIN_LIFT_RETRACT) {
        to_send = *last_sent_;
        if (pause_lift_remaining_ > 0) {
          const double target_z = pause_anchor_.z + pause_safe_lift_mm_;
          to_send.z = std::min(to_send.z + pause_lift_step_mm_, target_z);
          --pause_lift_remaining_;
        }
        if (pause_retract_remaining_ > 0) {
          const double target_e = pause_anchor_.e - resin_retract_length_mm_;
          to_send.e = std::max(to_send.e - pause_retract_step_mm_, target_e);
          --pause_retract_remaining_;
        }
        last_sent_ = to_send;
        if (pause_lift_remaining_ == 0 && pause_retract_remaining_ == 0) {
          publish_system_command("PAUSE_READY");
          state_.store(State::PAUSE_HOLD);
        }
      } else if (current_state == State::PAUSE_FIBER_CUT) {
        if (current_wait_ && !is_wait_cleared()) {
          to_send = *last_sent_;
        } else {
          if (current_wait_) {
            current_wait_.reset();
          }
          to_send = advance_fiber_pause_cut(*last_sent_);
          last_sent_ = to_send;
        }
      } else if (current_state == State::PAUSE_HOLD) {
      } else if (current_state == State::PAUSE_MATERIAL_CHANGE) {
        // 换料暂停：已在安全停靠点悬停，持续重发 last_sent_ 保活 KUKA，等待操作员 RESUME
      } else if (current_state == State::PAUSE_TOOL_HEAD_FAULT) {
        // 喷头异常暂停：在原位置持续重发 last_sent_ 保活 KUKA，等待人工处理后点击 RESUME
        if (tool_head_fault_resume_pending_.exchange(false)) {
          if (current_wait_) {
            triggered_event_pub_->publish(*current_wait_);
            last_event_seq_triggered_ = current_wait_->trigger_seq;
            state_.store(State::WAIT);
            RCLCPP_INFO(
              get_logger(),
              "RSI恢复喷头异常暂停，重新下发换头事件 %s (seq=%u, payload=%s)",
              current_wait_->event_type.c_str(),
              current_wait_->trigger_seq,
              current_wait_->payload.c_str());
          } else {
            state_.store(pre_pause_state_.load());
          }
        }
      } else if (current_state == State::PAUSE_RETURN) {
        to_send = *last_sent_;
        if (pause_anchor_valid_ &&
          (pause_return_remaining_ > 0 || to_send.z > pause_anchor_.z + 1e-6))
        {
          const double return_step = pause_anchor_.tool_id == 1 ?
            std::max(default_feed_mm_s_, 1e-9) * 0.004 : pause_lift_step_mm_;
          to_send.z -= return_step;
          if (to_send.z < pause_anchor_.z) {
            to_send.z = pause_anchor_.z;
          }
          if (pause_return_remaining_ > 0) {
            --pause_return_remaining_;
          }
          last_sent_ = to_send;
        } else if (pause_anchor_.tool_id == 2) {
          begin_resin_prime();
        } else {
          begin_extrude_realign();
        }
      } else if (current_state == State::PAUSE_RESIN_PRIME) {
        to_send = *last_sent_;
        if (pause_prime_remaining_ > 0) {
          const double prime_step = resin_prime_speed_mm_s_ * 0.004;
          const double target_e = pause_anchor_.e - resin_retract_length_mm_ +
            resin_prime_length_mm_;
          to_send.e = std::min(to_send.e + prime_step, target_e);
          --pause_prime_remaining_;
        } else if (pause_settle_wait_remaining_ > 0) {
          --pause_settle_wait_remaining_;
        }
        last_sent_ = to_send;
        if (pause_prime_remaining_ == 0 && pause_settle_wait_remaining_ == 0) {
          begin_extrude_realign();
        }
      } else if (current_state == State::PAUSE_EXTRUDE_REALIGN) {
        to_send = *last_sent_;
        if (current_wait_ && !is_wait_cleared()) {
        } else if (pause_realign_remaining_ > 0) {
          if (current_wait_) {
            current_wait_.reset();
          }
          --pause_realign_remaining_;
          last_sent_ = to_send;
        } else if (pause_anchor_valid_) {
          to_send = pause_anchor_;
          if (std::isfinite(pause_anchor_.e) && std::abs(pause_anchor_.e) > 1e-9) {
            if (pause_e_offset_active_ && pause_e_offset_tool_ == pause_anchor_.tool_id) {
              pause_e_offset_ += pause_anchor_.e;
            } else {
              pause_e_offset_ = pause_anchor_.e;
            }
            pause_e_offset_tool_ = pause_anchor_.tool_id;
            pause_e_offset_path_id_ = pause_anchor_.path_id;
            pause_e_offset_active_ = true;
          }
          to_send.e = 0.0;
          last_sent_ = to_send;
          pause_anchor_valid_ = false;
          pause_request_active_.store(false);
          pause_anchor_pending_.store(false);
          state_.store(State::RUN);
        } else {
          pause_request_active_.store(false);
          pause_anchor_pending_.store(false);
          state_.store(State::RUN);
        }
      } else if (current_state == State::ABORT) {
        // ABORT: 在last_sent_基础上逐帧Z轴抬升
        if (abort_lift_remaining_.load() > 0) {
          to_send = *last_sent_;
          to_send.z += abort_step_mm_;
          to_send.e = last_sent_->e; // 挤出量冻结
          last_sent_ = to_send;
          abort_lift_remaining_.fetch_sub(1);
        } else {
          // 抬升完成，切断UDP循环
          RCLCPP_WARN(get_logger(), "ABORT Z轴抬升完成(%.1fmm)，切断RSI通信", abort_lift_mm_);
          // 先发送最后一帧回复，然后退出循环
          RsiHeartBeat hb;
          populate_heartbeat(hb, ipoc, to_send, kuka_pose);
          heartbeat_pub_->publish(hb);

          std::string reply = build_reply(ipoc, to_send);
          if (have_frame) {
            frame.state = static_cast<uint8_t>(State::ABORT);
            fill_frame_cmd(frame, to_send, false);
            std::strncpy(
              frame.ipoc_raw, ipoc.c_str(),
              runtime_logging::RsiTelemetryFrame::kMaxIpocLen);
            frame.ipoc_valid = !ipoc.empty() && ipoc != "0";
          }
          send_rsi(reply, remote, remote_len, have_frame ? &frame : nullptr);

          run_udp_.store(false); // 退出UDP循环 → KUKA通信中断 → 安全制动
          continue;
        }
      }

      //发布RSI心跳包  携带本周期实际使用的seq 供UART对齐
      RsiHeartBeat hb;
      populate_heartbeat(hb, ipoc, to_send, kuka_pose);
      heartbeat_pub_->publish(hb);
      current_correction_pub_->publish(to_send);

      //回复XML
      std::string reply = build_reply(ipoc, to_send);
      {
        std_msgs::msg::String sent_msg;
        sent_msg.data = reply;
        sent_xml_pub_->publish(sent_msg);
      }
      if (have_frame) {
        frame.state = static_cast<uint8_t>(state_.load());
        fill_frame_cmd(frame, to_send, next_seq_ != next_seq_before);
        std::strncpy(
          frame.ipoc_raw, ipoc.c_str(),
          runtime_logging::RsiTelemetryFrame::kMaxIpocLen);
        frame.ipoc_valid = !ipoc.empty() && ipoc != "0";
      }
      send_rsi(reply, remote, remote_len, have_frame ? &frame : nullptr);

    }
  }

  // sendto + telemetry capture: never blocks on the logging ring.
  void send_rsi(
    const std::string & reply,
    const sockaddr_in & remote, socklen_t remote_len,
    runtime_logging::RsiTelemetryFrame * frame)
  {
    errno = 0;
    const ssize_t sent = sendto(
      sockfd_, reply.c_str(), reply.size(), 0,
      reinterpret_cast<const sockaddr *>(&remote), remote_len);
    if (!frame) {
      return;
    }
    frame->tx_mono_ns = runtime_logging::clock_monotonic_ns();
    frame->send_errno = sent < 0 ? errno : 0;
    frame->send_ok = sent == static_cast<ssize_t>(reply.size());
    frame->tx_len = sent > 0 ? static_cast<uint32_t>(sent) : 0;
    std::memcpy(
      frame->tx.data(), reply.c_str(),
      std::min(reply.size(), frame->tx.size()));
    if (!rsi_ring_->try_push(std::move(*frame))) {
      rsi_dropped_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  void fill_frame_cmd(
    runtime_logging::RsiTelemetryFrame & f,
    const TrajectoryPoint & tp,
    bool seq_valid)
  {
    f.seq_used = tp.seq;
    f.seq_valid = seq_valid;
    f.path_id = tp.path_id;
    f.tool_id = tp.tool_id;
    f.cmd_x = tp.x;
    f.cmd_y = tp.y;
    f.cmd_z = tp.z;
    f.cmd_a = tp.a;
    f.cmd_b = tp.b;
    f.cmd_c = tp.c;
    f.cmd_e = tp.e;
  }

  // Relay thread: pop frames -> parse -> encode -> IPC. Never touches UDP.
  void rsi_relay_loop()
  {
    auto next_connect = std::chrono::steady_clock::now();
    auto next_status = std::chrono::steady_clock::now();
    bool status_hello_sent = false;
    while (rsi_relay_running_.load()) {
      if (!runtime_log_ready_.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      bool did_work = false;
      while (auto item = rsi_ring_->try_pop()) {
        did_work = true;
        process_rsi_frame(*item);
      }
      {
        std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
        if (!rsi_ipc_.connected()) {
          status_hello_sent = false;
          if (std::chrono::steady_clock::now() >= next_connect) {
            if (rsi_ipc_.connect_to(runtime_log_socket_)) {
              RCLCPP_INFO(
                get_logger(), "RSI telemetry IPC connected: %s",
                runtime_log_socket_.c_str());
            }
            next_connect = std::chrono::steady_clock::now() +
              std::chrono::milliseconds(500);
          }
        }
        if (rsi_ipc_.connected()) {
          rsi_ipc_.drain();
        }
      }
      if (rsi_ipc_.connected() &&
        std::chrono::steady_clock::now() >= next_status)
      {
        send_producer_status(status_hello_sent ? "periodic" : "hello");
        status_hello_sent = true;
        next_status = std::chrono::steady_clock::now() +
          std::chrono::seconds(1);
      }
      if (!did_work) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
    // Drain remaining frames on shutdown.
    if (runtime_log_ready_.load(std::memory_order_acquire)) {
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(shutdown_drain_ms_);
      while (std::chrono::steady_clock::now() < deadline) {
        auto item = rsi_ring_->try_pop();
        if (!item) {break;}
        process_rsi_frame(*item);
      }
      const size_t leftover = rsi_ring_->size();
      if (leftover > 0) {
        rsi_dropped_.fetch_add(leftover);
        RCLCPP_WARN(
          get_logger(),
          "RSI telemetry shutdown: %zu frames left in ring (dropped)",
          leftover);
      }
      send_final_producer_status(deadline);
    }
  }

  void process_rsi_frame(const runtime_logging::RsiTelemetryFrame & frame)
  {
    const uint64_t seq = rsi_record_seq_.load();
    const auto rec = runtime_logging::project_rsi_frame(frame, seq);
    ++rsi_record_seq_;
    const std::string json = runtime_logging::encode_record_json(
      rec, run_id_, producer_id_, 1);
    std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
    if (rsi_ipc_.queue_message(json)) {
      if (rsi_records_sent_.load() == 0) {
        first_rsi_record_seq_ = seq;
      }
      ++rsi_records_sent_;
    }
  }

  void send_producer_status(const char * phase)
  {
    runtime_logging::ProducerStatus st;
    st.producer_id = producer_id_;
    st.run_id = run_id_;
    st.producer_epoch = 1;
    st.phase = phase;
    st.first_record_seq = first_rsi_record_seq_;
    st.last_record_seq =
      rsi_records_sent_.load() == 0 ? 0 : rsi_record_seq_.load() - 1;
    st.sent_records = rsi_records_sent_.load();
    st.ring_dropped = rsi_dropped_.load();
    st.ipc_dropped = rsi_ipc_.dropped();
    st.send_errors = rsi_ipc_.send_errors();
    st.pending_messages = rsi_ipc_.pending();
    st.pending_bytes = rsi_ipc_.pending_bytes();
    st.connected = rsi_ipc_.connected();
    const std::string json = runtime_logging::encode_producer_status_json(st);
    std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
    rsi_ipc_.queue_message(json);
    if (rsi_ipc_.connected()) {
      rsi_ipc_.drain();
    }
  }

  void send_final_producer_status(
    const std::chrono::steady_clock::time_point & deadline)
  {
    {
      std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
      if (!rsi_ipc_.connected()) {
        rsi_ipc_.connect_to(runtime_log_socket_);
      }
    }
    send_producer_status("final");
    while (std::chrono::steady_clock::now() < deadline) {
      bool empty = false;
      {
        std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
        if (!rsi_ipc_.connected()) {break;}
        rsi_ipc_.drain();
        empty = rsi_ipc_.pending() == 0;
      }
      if (empty) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::lock_guard<std::mutex> lk(rsi_ipc_mutex_);
    if (rsi_ipc_.pending() > 0 || !rsi_ipc_.connected()) {
      RCLCPP_WARN(
        get_logger(),
        "RSI telemetry shutdown: final status not fully flushed "
        "(pending=%zu bytes, connected=%d, errno=%d)",
        rsi_ipc_.pending_bytes(), rsi_ipc_.connected() ? 1 : 0,
        rsi_ipc_.last_errno());
    }
  }

  std::optional<TrajectoryPoint> pop_next_traj()
  {
    std::lock_guard<std::mutex> lk(traj_mutex_);
    if (traj_queue_.empty()) {return std::nullopt;}
    auto tp = traj_queue_.front();
    traj_queue_.pop_front();
    return tp;
  }

  std::optional<PlannedEvent> pop_next_event()
  {
    std::lock_guard<std::mutex> lk(event_mutex_);
    if (event_queue_.empty()) {return std::nullopt;}
    auto ev = event_queue_.front();
    event_queue_.pop_front();
    return ev;
  }

  bool is_nonblocking_event(const PlannedEvent & ev) const
  {
    return ev.event_type == "cut";
  }

  bool is_wait_cleared()
  {
    std::lock_guard<std::mutex> lk(ready_mutex_);
    if (!ready_ack_.ready_for_motion) {return false;}
    if (!current_wait_) {
      return true;                    // 初始WAIT：仅需全局ready
    }
    if (ready_ack_.ready_event_seq != current_wait_->trigger_seq) {return false;}
    return ready_ack_.ready_event_type == current_wait_->event_type;
  }

  bool should_enter_wait(uint32_t next_seq)//进入事件判断
  {
    std::lock_guard<std::mutex> lk(event_mutex_);
    if (event_queue_.empty()) {return false;}
    //如果事件队头的trigger_seq已经到达或者超过当前轨迹序号，就进入等待
    return event_queue_.front().trigger_seq <= next_seq;
  }

  bool has_event_between(uint32_t from_seq, uint32_t to_seq)
  {
    if (from_seq >= to_seq) {return false;}
    std::lock_guard<std::mutex> lk(event_mutex_);
    for (const auto & ev : event_queue_) {
      if (ev.trigger_seq >= from_seq && ev.trigger_seq < to_seq) {
        return true;
      }
    }
    return false;
  }

  bool is_event_seq(uint32_t seq)
  {
    std::lock_guard<std::mutex> lk(event_mutex_);
    return event_seq_seen_.find(seq) != event_seq_seen_.end();
  }

  bool advance_startup_preheat(bool & hold_traj)
  {
    hold_traj = false;
    if (!startup_preheat_checked_) {
      constexpr uint32_t kStartupGatherMaxCycles = 25u;
      std::deque<rsi_server::StartupEventRecord> records;
      uint32_t first_traj_seq = std::numeric_limits<uint32_t>::max();
      bool has_traj = false;
      {
        std::lock_guard<std::mutex> tlk(traj_mutex_);
        if (!traj_queue_.empty()) {
          has_traj = true;
          first_traj_seq = traj_queue_.front().seq;
        }
      }
      bool need_wait_gather = false;
      {
        std::lock_guard<std::mutex> elk(event_mutex_);
        if (event_queue_.empty()) {
          if (has_traj) {
            startup_preheat_checked_ = true;
          }
          return false;
        }
        if (!rsi_server::is_startup_thermal_or_fan_event(event_queue_.front().event_type) ||
          event_queue_.front().trigger_seq >= first_traj_seq)
        {
          startup_preheat_checked_ = true;
          return false;
        }
        bool has_non_startup_event = false;
        for (const auto & ev : event_queue_) {
          if (!rsi_server::is_startup_thermal_or_fan_event(ev.event_type)) {
            has_non_startup_event = true;
            break;
          }
        }
        if (!has_traj && !has_non_startup_event &&
          startup_gather_cycles_ < kStartupGatherMaxCycles)
        {
          ++startup_gather_cycles_;
          need_wait_gather = true;
        } else {
          for (const auto & ev : event_queue_) {
            records.push_back(rsi_server::StartupEventRecord{
              ev.event_type, ev.payload, ev.event_src_line, ev.trigger_seq});
          }
        }
      }
      if (need_wait_gather) {
        hold_traj = true;
        return true;
      }

      const auto plan = rsi_server::build_startup_preheat_plan(
        records,
        first_traj_seq,
        [this]() { return next_pause_event_seq(); });
      startup_preheat_checked_ = true;

      if (plan.active) {
        {
          std::lock_guard<std::mutex> elk(event_mutex_);
          for (size_t i = 0; i < plan.consumed_event_count && !event_queue_.empty(); ++i) {
            event_queue_.pop_front();
          }
        }
        startup_preheat_queue_.assign(plan.steps.begin(), plan.steps.end());
        startup_preheat_resume_seq_ = plan.resume_seq;
        RCLCPP_INFO(
          get_logger(),
          "启用启动预热流程：先关闭双喷头风扇，再按顺序并行下发加热任务并等待达到20°C阈值后开启风扇 "
          "(原事件数=%zu, 执行步骤=%zu, 续接seq=%u)",
          plan.consumed_event_count, startup_preheat_queue_.size(), plan.resume_seq);
      }
    }

    if (startup_preheat_queue_.empty()) {
      if (startup_preheat_resume_seq_) {
        if (next_seq_ < *startup_preheat_resume_seq_) {
          next_seq_ = *startup_preheat_resume_seq_;
        }
        startup_preheat_resume_seq_.reset();
      }
      return false;
    }

    while (!startup_preheat_queue_.empty()) {
      const auto step = startup_preheat_queue_.front();
      startup_preheat_queue_.pop_front();
      PlannedEvent ev;
      ev.stamp = now();
      ev.event_type = step.event.event_type;
      ev.payload = step.event.payload;
      ev.event_src_line = step.event.event_src_line;
      ev.trigger_seq = step.event.trigger_seq;
      triggered_event_pub_->publish(ev);
      if (ev.trigger_seq < kSyntheticPauseEventSeqBase) {
        last_event_seq_triggered_ = ev.trigger_seq;
      }
      if (step.wait_for_ready) {
        current_wait_ = ev;
        state_.store(State::WAIT);
        hold_traj = true;
        return true;
      }
    }

    hold_traj = true;
    return true;
  }

  void on_print_test_command(const std::string & cmd)
  {
    if (cmd == "RESET") {
      if (state_.load() == State::ABORT) {
        RCLCPP_WARN(get_logger(), "测试模式 RESET 被拒绝：RSI 已 ABORT");
        return;
      }
      {
        std::lock_guard<std::mutex> lk(traj_mutex_);
        traj_queue_.clear();
      }
      {
        std::lock_guard<std::mutex> lk(event_mutex_);
        event_queue_.clear();
        event_seq_seen_.clear();
      }
      current_wait_.reset();
      startup_preheat_queue_.clear();
      startup_preheat_resume_seq_.reset();
      startup_preheat_checked_ = true;
      first_traj_sent_ = false;
      startup_gather_cycles_ = 0;
      clear_pause_extrude_offset();
      material_change_payload_.clear();
      tool_head_fault_resume_pending_.store(false);
      next_seq_ = 0;
      resync_sent_ = false;
      last_event_seq_triggered_.reset();
      prev_hb_cmd_reset_pending_.store(true, std::memory_order_release);
      state_.store(State::RUN);
      pre_pause_state_.store(State::RUN);
      RCLCPP_INFO(get_logger(), "测试模式重置 RSI 队列并保持当前修正量");
    }
  }

  void publish_system_command(const std::string & cmd)
  {
    std_msgs::msg::String msg;
    msg.data = cmd;
    system_cmd_pub_->publish(msg);
  }

  void capture_pause_anchor(const TrajectoryPoint & tp)
  {
    pause_anchor_ = tp;
    pause_anchor_valid_ = true;
    pause_anchor_pending_.store(false);
    pause_settle_remaining_ = static_cast<int>(std::ceil(0.050 / 0.004));
    state_.store(State::PAUSE_SETTLE);
  }

  int frames_for(double distance_mm, double speed_mm_s) const
  {
    if (!(distance_mm > 0.0) || !(speed_mm_s > 0.0)) {
      return 0;
    }
    return static_cast<int>(std::ceil(distance_mm / (speed_mm_s * 0.004)));
  }

  void clear_pause_extrude_offset()
  {
    pause_e_offset_ = 0.0;
    pause_e_offset_tool_ = 0;
    pause_e_offset_path_id_ = 0;
    pause_e_offset_active_ = false;
  }

  void apply_pause_extrude_offset(TrajectoryPoint & tp)
  {
    if (!pause_e_offset_active_) {
      return;
    }
    if (tp.tool_id != pause_e_offset_tool_) {
      clear_pause_extrude_offset();
      return;
    }
    if (tp.path_id != pause_e_offset_path_id_ && std::abs(tp.e) <= 1e-6) {
      clear_pause_extrude_offset();
      return;
    }
    tp.e -= pause_e_offset_;
  }

  uint32_t next_pause_event_seq()
  {
    ++pause_event_seq_;
    if (pause_event_seq_ < kSyntheticPauseEventSeqBase) {
      pause_event_seq_ = kSyntheticPauseEventSeqBase + 1u;
    }
    return pause_event_seq_;
  }

  void publish_pause_event(
    const std::string & type, const std::string & payload, uint32_t trigger_seq)
  {
    PlannedEvent ev;
    ev.event_type = type;
    ev.payload = payload;
    ev.trigger_seq = trigger_seq;
    triggered_event_pub_->publish(ev);
  }

  void publish_pause_event(const std::string & type, const std::string & payload)
  {
    publish_pause_event(type, payload, next_pause_event_seq());
  }

  void begin_resin_pause_motion()
  {
    pause_lift_remaining_ = frames_for(pause_safe_lift_mm_, pause_lift_speed_mm_s_);
    pause_retract_remaining_ = frames_for(
      resin_retract_length_mm_, resin_retract_speed_mm_s_);
    pause_retract_step_mm_ = resin_retract_speed_mm_s_ * 0.004;
    state_.store(State::PAUSE_RESIN_LIFT_RETRACT);
  }

  void begin_resin_prime()
  {
    pause_prime_remaining_ = frames_for(
      resin_prime_length_mm_, resin_prime_speed_mm_s_);
    pause_settle_wait_remaining_ = static_cast<int>(
      std::ceil(std::max(0.0, prime_settle_s_) / 0.004));
    state_.store(State::PAUSE_RESIN_PRIME);
  }

  void begin_fiber_pause_cut()
  {
    pause_cut_stage_ = 0;
    pause_cut_stage_remaining_ = 1;
    pause_cut_sync_target_ = 1;
    publish_pause_event("extrude_reset", "1");
    state_.store(State::PAUSE_FIBER_CUT);
  }

  TrajectoryPoint advance_fiber_pause_cut(TrajectoryPoint tp)
  {
    const double feed = std::max(default_feed_mm_s_, 1e-9);
    const double lift_step = feed * 0.004;
    if (pause_cut_stage_ == 0) {
      if (pause_cut_stage_remaining_ > 0) {
        --pause_cut_stage_remaining_;
      } else {
        publish_pause_event("cut", "1 sync_v1:2");
        pause_cut_stage_ = 1;
        pause_cut_stage_remaining_ = frames_for(cut_lift_mm_, feed);
      }
    } else if (pause_cut_stage_ == 1) {
      if (pause_cut_stage_remaining_ > 0) {
        const double target_z = pause_anchor_.z + cut_lift_mm_;
        const double target_e = cut_lift_mm_;
        tp.z = std::min(tp.z + lift_step, target_z);
        tp.e = std::min(tp.e + lift_step, target_e);
        --pause_cut_stage_remaining_;
      } else {
        const uint32_t ev_seq = next_pause_event_seq();
        current_wait_ = PlannedEvent();
        current_wait_->event_type = "extrude_sync";
        current_wait_->trigger_seq = ev_seq;
        publish_pause_event(
          "extrude_sync", "1 " + std::to_string(cut_lift_mm_) + " 30000", ev_seq);
        pause_cut_stage_ = 2;
        pause_cut_stage_remaining_ = frames_for(cut_retract_delay_s_ * feed, feed);
      }
    } else if (pause_cut_stage_ == 2) {
      if (pause_cut_stage_remaining_ > 0) {
        --pause_cut_stage_remaining_;
      } else {
        const double retract_mm = std::max(0.0, cut_lift_mm_ * cut_retract_ratio_);
        tp.e = 0.0;
        publish_pause_event("extrude_reset", "1");
        pause_cut_stage_ = 3;
        pause_cut_stage_remaining_ = frames_for(retract_mm, feed);
      }
    } else if (pause_cut_stage_ == 3) {
      const double retract_mm = std::max(0.0, cut_lift_mm_ * cut_retract_ratio_);
      const double retract_target_e = retract_mm > 1e-9 ? -retract_mm : 0.0;
      if (pause_cut_stage_remaining_ > 0) {
        tp.e = std::max(tp.e - lift_step, retract_target_e);
        --pause_cut_stage_remaining_;
      } else {
        const uint32_t ev_seq = next_pause_event_seq();
        current_wait_ = PlannedEvent();
        current_wait_->event_type = "extrude_sync";
        current_wait_->trigger_seq = ev_seq;
        publish_pause_event(
          "extrude_sync", "1 " + std::to_string(retract_target_e) + " 30000", ev_seq);
        pause_cut_stage_ = 4;
        pause_cut_stage_remaining_ = frames_for(cut_travel_delay_s_ * feed, feed);
      }
    } else if (pause_cut_stage_ == 4) {
      if (pause_cut_stage_remaining_ > 0) {
        --pause_cut_stage_remaining_;
      } else {
        publish_system_command("PAUSE_READY");
        state_.store(State::PAUSE_HOLD);
      }
    }
    return tp;
  }

  void begin_extrude_realign()
  {
    const uint32_t ev_seq = next_pause_event_seq();
    current_wait_ = PlannedEvent();
    current_wait_->event_type = "extrude_reset";
    current_wait_->trigger_seq = ev_seq;
    publish_pause_event(
      "extrude_reset", std::to_string(pause_anchor_.tool_id), ev_seq);
    pause_realign_remaining_ = 1;
    state_.store(State::PAUSE_EXTRUDE_REALIGN);
  }

  void begin_pause_return()
  {
    const double lift = std::abs(last_sent_->z - pause_anchor_.z);
    const double return_speed = pause_anchor_.tool_id == 1 ?
      std::max(default_feed_mm_s_, 1e-9) : pause_lift_speed_mm_s_;
    pause_return_remaining_ = frames_for(lift, return_speed);
    state_.store(State::PAUSE_RETURN);
  }

  void on_system_command(const std::string & cmd)
  {
    if (cmd == "REQUEST_PAUSE") {
      State cur = state_.load();
      if (cur == State::ABORT || pause_request_active_.load() ||
        cur == State::PAUSE_SETTLE || cur == State::PAUSE_RESIN_LIFT_RETRACT ||
        cur == State::PAUSE_RESIN_PRIME || cur == State::PAUSE_FIBER_CUT ||
        cur == State::PAUSE_HOLD || cur == State::PAUSE_MATERIAL_CHANGE ||
        cur == State::PAUSE_TOOL_HEAD_FAULT ||
        cur == State::PAUSE_RETURN || cur == State::PAUSE_EXTRUDE_REALIGN) {
        return;
      }
      pause_request_active_.store(true);
      pause_anchor_pending_.store(true);
      pre_pause_state_.store(cur);
      if (cur != State::WAIT) {
        state_.store(State::PAUSE_ARMED);
      }
      RCLCPP_INFO(get_logger(), "RSI收到REQUEST_PAUSE，当前周期后锁定实际发送帧");
    } else if (cmd == "PAUSE") {
      State cur = state_.load();
      if (cur == State::PAUSE || cur == State::PAUSE_MATERIAL_CHANGE ||
        cur == State::PAUSE_TOOL_HEAD_FAULT || cur == State::ABORT) {
        return;
      }
      pre_pause_state_.store(cur);
      state_.store(State::PAUSE);
      RCLCPP_INFO(get_logger(), "RSI收到PAUSE命令，冻结轨迹推进");
    } else if (cmd == "TOOL_HEAD_FAULT_PAUSE") {
      State cur = state_.load();
      if (cur == State::ABORT || cur == State::PAUSE_TOOL_HEAD_FAULT) {
        return;
      }
      tool_head_fault_resume_pending_.store(false);
      pre_pause_state_.store(cur);
      state_.store(State::PAUSE_TOOL_HEAD_FAULT);
      RCLCPP_ERROR(
        get_logger(),
        "RSI收到TOOL_HEAD_FAULT_PAUSE命令，在原位置保活暂停，等待人工处理后点击RESUME");
    } else if (cmd == "RESUME") {
      State cur = state_.load();
      if (cur == State::PAUSE_MATERIAL_CHANGE) {
        material_change_payload_.clear();
        state_.store(State::RUN);
        RCLCPP_INFO(get_logger(), "RSI收到RESUME命令，结束换料暂停并继续执行后续阶段");
        return;
      } else if (cur == State::PAUSE_TOOL_HEAD_FAULT) {
        pause_request_active_.store(false);
        pause_anchor_pending_.store(false);
        tool_head_fault_resume_pending_.store(true);
        RCLCPP_INFO(
          get_logger(),
          "RSI收到RESUME命令，准备退出喷头异常暂停并重新下发换头任务");
        return;
      } else if (cur == State::PAUSE_HOLD && pause_anchor_valid_) {
        begin_pause_return();
      } else if (cur == State::PAUSE || cur == State::PAUSE_ARMED) {
        pause_request_active_.store(false);
        pause_anchor_pending_.store(false);
        state_.store(pre_pause_state_.load());
      } else {
        return;
      }
      RCLCPP_INFO(get_logger(), "RSI收到RESUME命令，按暂停锚点恢复");
    } else if (cmd == "ABORT") {
      if (state_.load() == State::ABORT) {
        return;                                   // 已在终止流程
      }
      startup_preheat_queue_.clear();
      startup_preheat_resume_seq_.reset();
      tool_head_fault_resume_pending_.store(false);
      int frames = static_cast<int>(abort_lift_mm_ / abort_step_mm_);
      abort_lift_remaining_.store(frames);
      state_.store(State::ABORT);
      RCLCPP_WARN(
        get_logger(), "RSI收到ABORT命令，开始Z轴抬升 %.1fmm (%d帧)",
        abort_lift_mm_, frames);
    }
  }

  std::string extract_ipoc(const std::string & xml)//提取时间戳
  {
    const std::string tag_open = "<IPOC>";
    const std::string tag_close = "</IPOC>";
    auto s = xml.find(tag_open);
    if (s == std::string::npos) {return "0";}
    s += tag_open.size();
    auto e = xml.find(tag_close, s);
    if (e == std::string::npos) {return "0";}
    return xml.substr(s, e - s);
  }

  struct _PoseXYZABC
  {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double a{0.0};
    double b{0.0};
    double c{0.0};
  };

  void populate_heartbeat(
    RsiHeartBeat & hb,
    const std::string & ipoc,
    const TrajectoryPoint & to_send,
    const std::optional<_PoseXYZABC> & kuka_pose)
  {
    hb.stamp = now();
    hb.ipoc = ipoc;
    hb.seq_used = to_send.seq;
    hb.tool_id = to_send.tool_id;
    hb.extrude_abs = to_send.e;
    const bool pos_valid =
      kuka_pose.has_value() &&
      std::isfinite(kuka_pose->x) &&
      std::isfinite(kuka_pose->y) &&
      std::isfinite(kuka_pose->z);
    hb.pos_valid = pos_valid;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    hb.pos_x = pos_valid ? kuka_pose->x : nan;
    hb.pos_y = pos_valid ? kuka_pose->y : nan;
    hb.pos_z = pos_valid ? kuka_pose->z : nan;
    hb.cmd_x = to_send.x;
    hb.cmd_y = to_send.y;
    hb.cmd_z = to_send.z;
    hb.move_type = to_send.move_type;
    if (prev_hb_cmd_reset_pending_.exchange(false, std::memory_order_acq_rel)) {
      prev_hb_cmd_valid_ = false;
    }
    bool cmd_stationary = false;
    if (prev_hb_cmd_valid_) {
      const double dx = to_send.x - prev_hb_cmd_x_;
      const double dy = to_send.y - prev_hb_cmd_y_;
      const double dz = to_send.z - prev_hb_cmd_z_;
      cmd_stationary = (dx * dx + dy * dy + dz * dz) <= 1e-12;
    }
    prev_hb_cmd_x_ = to_send.x;
    prev_hb_cmd_y_ = to_send.y;
    prev_hb_cmd_z_ = to_send.z;
    prev_hb_cmd_valid_ = true;
    hb.cmd_stationary = cmd_stationary;
  }

  std::optional<_PoseXYZABC> parse_kuka_xyzabc(const std::string & data_str)
  {
    _PoseXYZABC pose;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    pose.x = nan;
    pose.y = nan;
    pose.z = nan;
    pose.a = nan;
    pose.b = nan;
    pose.c = nan;
    bool found_any = false;

    // 仅解析属性格式：X="..." Y="..." Z="..." A="..." B="..." C="..."
    static const std::regex attr_re(
      R"re(\b([XYZABC])\s*=\s*"([-+]?\d*\.?\d+)")re",
      std::regex::icase);
    try {
      for (std::sregex_iterator it(data_str.begin(), data_str.end(), attr_re), end; it != end;
        ++it)
      {
        char key = static_cast<char>(std::toupper(static_cast<unsigned char>((*it)[1].str()[0])));
        double val = std::stod((*it)[2].str());
        found_any = true;
        switch (key) {
          case 'X': pose.x = val; break;
          case 'Y': pose.y = val; break;
          case 'Z': pose.z = val; break;
          case 'A': pose.a = val; break;
          case 'B': pose.b = val; break;
          case 'C': pose.c = val; break;
          default: break;
        }
      }
    } catch (...) {
      return std::nullopt;
    }

    if (!found_any) {
      return std::nullopt;
    }
    return pose;
  }

  std::string build_reply(const std::string & ipoc, const TrajectoryPoint & tp)
  {
    char xml[512];

    snprintf(
      xml, sizeof(xml),
      "<Sen Type=\"%s\">\r\n"
      "<PosCorr X=\"%.*f\" Y=\"%.*f\" Z=\"%.*f\" A=\"%.*f\" B=\"%.*f\" C=\"%.*f\"/>\r\n"
      "<Stop>0</Stop>\r\n"
      "<IPOC>%s</IPOC>\r\n"
      "</Sen>",
      sen_type_.c_str(),
      decimal_precision_, tp.x,
      decimal_precision_, tp.y,
      decimal_precision_, tp.z,
      decimal_precision_, tp.a,
      decimal_precision_, tp.b,
      decimal_precision_, tp.c,
      ipoc.c_str());
    return std::string(xml);
  }
};


int main(int argc, char ** argv)
{
  std::signal(SIGPIPE, SIG_IGN);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RSINode>());
  rclcpp::shutdown();
  return 0;
}
