#pragma once

#include <cmath>
#include <optional>
#include <string>

namespace uart_bridge
{

/**
 * 追踪单喷头或双喷头并行加热的到达阈值状态。
 *
 * - 收到 heat_resin_start / heat_cf_start：登记对应通道加热目标并进入并行合流等待态
 *   (awaiting_parallel_barrier_ = true)，期间不允许提前判定完成。
 * - 收到 heat_resin / heat_cf：若处于并行合流等待态，则保留已登记通道并追加当前通道，
 *   解除 barrier 后要求所有已登记通道同时达到温度阈值；否则按单喷头加热追踪。
 * - 同时校验下位机回传的 target_temp 与期望目标一致，防止开机旧 STAT (target=0)
 *   在低温环境下误判为已达温。
 */
class HeatWaitTracker
{
public:
  struct ChannelTarget
  {
    bool active{false};
    float target_temp{0.0f};
    bool has_expected_target{false};
  };

  void reset()
  {
    cf_ = ChannelTarget{};
    resin_ = ChannelTarget{};
    awaiting_parallel_barrier_ = false;
  }

  void register_parallel_start(const std::string & wire_event_type, std::optional<float> target)
  {
    if (!awaiting_parallel_barrier_) {
      reset();
    }
    set_channel(wire_event_type, target);
    awaiting_parallel_barrier_ = true;
  }

  void register_heat_wait(const std::string & wire_event_type, std::optional<float> target)
  {
    if (!awaiting_parallel_barrier_) {
      reset();
    }
    set_channel(wire_event_type, target);
    awaiting_parallel_barrier_ = false;
  }

  bool has_active() const
  {
    return awaiting_parallel_barrier_ || cf_.active || resin_.active;
  }

  bool awaiting_parallel_barrier() const
  {
    return awaiting_parallel_barrier_;
  }

  bool cf_active() const
  {
    return cf_.active;
  }

  bool resin_active() const
  {
    return resin_.active;
  }

  bool is_ready(
    const std::string & current_event_type,
    float stat_target_cf,
    bool cf_temp_ready,
    float stat_target_resin,
    bool resin_temp_ready,
    float target_match_eps = 1.0f) const
  {
    if (awaiting_parallel_barrier_) {
      return false;
    }

    if (!cf_.active && !resin_.active) {
      if (current_event_type == "heat_cf") {
        return cf_temp_ready;
      }
      if (current_event_type == "heat_resin") {
        return resin_temp_ready;
      }
      return false;
    }

    if (cf_.active) {
      if (cf_.has_expected_target &&
        std::abs(stat_target_cf - cf_.target_temp) > target_match_eps)
      {
        return false;
      }
      if (!cf_temp_ready) {
        return false;
      }
    }

    if (resin_.active) {
      if (resin_.has_expected_target &&
        std::abs(stat_target_resin - resin_.target_temp) > target_match_eps)
      {
        return false;
      }
      if (!resin_temp_ready) {
        return false;
      }
    }

    return true;
  }

private:
  void set_channel(const std::string & wire_event_type, std::optional<float> target)
  {
    ChannelTarget next;
    next.active = true;
    if (target.has_value() && std::isfinite(*target)) {
      next.target_temp = *target;
      next.has_expected_target = true;
    }
    if (wire_event_type == "heat_cf") {
      cf_ = next;
    } else if (wire_event_type == "heat_resin") {
      resin_ = next;
    }
  }

  ChannelTarget cf_{};
  ChannelTarget resin_{};
  bool awaiting_parallel_barrier_{false};
};

}  // namespace uart_bridge
