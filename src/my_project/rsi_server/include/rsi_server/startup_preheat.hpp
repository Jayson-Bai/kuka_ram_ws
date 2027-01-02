#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace rsi_server
{

struct StartupEventRecord
{
  std::string event_type;
  std::string payload;
  int32_t event_src_line{-1};
  uint32_t trigger_seq{0};
};

struct StartupPreheatStep
{
  StartupEventRecord event;
  bool wait_for_ready{true};
};

struct StartupPreheatPlan
{
  bool active{false};
  size_t consumed_event_count{0};
  uint32_t resume_seq{0};
  std::vector<StartupPreheatStep> steps;
};

inline bool is_startup_thermal_or_fan_event(const std::string & event_type)
{
  return event_type == "fan_resin" || event_type == "fan_cf" ||
         event_type == "heat_resin" || event_type == "heat_cf";
}

inline std::optional<double> parse_positive_temp_payload(const std::string & payload)
{
  try {
    size_t idx = 0;
    const double value = std::stod(payload, &idx);
    if (idx == 0 || !std::isfinite(value) || value <= 0.0) {
      return std::nullopt;
    }
    return value;
  } catch (...) {
    return std::nullopt;
  }
}

inline std::optional<bool> parse_fan_enable_payload(const std::string & payload)
{
  try {
    size_t idx = 0;
    const long value = std::stol(payload, &idx, 10);
    if (idx == 0) {
      return std::nullopt;
    }
    return value != 0;
  } catch (...) {
    return std::nullopt;
  }
}

inline std::string to_parallel_heat_start_event_type(const std::string & event_type)
{
  if (event_type == "heat_resin") {
    return "heat_resin_start";
  }
  if (event_type == "heat_cf") {
    return "heat_cf_start";
  }
  return event_type;
}

/**
 * 识别并编排任务启动阶段（第一条轨迹执行前）的风扇与加热事件组：
 * 1. 先明确下发两个喷头的关闭风扇任务（fan_resin 0, fan_cf 0）；
 * 2. 直接按顺序下发加热任务；双喷头同时加热时首路使用非阻塞 *_start 立即下发，
 *    次路合流进入温度阈值等待，让两个喷头并行升温；
 * 3. 待加热达到温度阈值后，再打开对应风扇（一直保持开启）。
 *
 * 若启动头部不包含任何正温度加热事件，则保持原事件队列不变。
 */
inline StartupPreheatPlan build_startup_preheat_plan(
  const std::deque<StartupEventRecord> & event_queue,
  uint32_t first_traj_seq,
  const std::function<uint32_t()> & next_synthetic_seq)
{
  StartupPreheatPlan plan;
  if (event_queue.empty()) {
    return plan;
  }

  size_t prefix_count = 0;
  while (prefix_count < event_queue.size()) {
    const auto & ev = event_queue[prefix_count];
    if (ev.trigger_seq >= first_traj_seq) {
      break;
    }
    if (!is_startup_thermal_or_fan_event(ev.event_type)) {
      break;
    }
    ++prefix_count;
  }

  if (prefix_count == 0) {
    return plan;
  }

  bool fan_resin_seen = false;
  bool fan_resin_target = false;
  bool fan_cf_seen = false;
  bool fan_cf_target = false;

  struct HeatChoice
  {
    StartupEventRecord record;
    size_t order{0};
  };
  std::optional<HeatChoice> resin_heat;
  std::optional<HeatChoice> cf_heat;

  uint32_t max_consumed_seq = 0;
  for (size_t i = 0; i < prefix_count; ++i) {
    const auto & ev = event_queue[i];
    if (i == 0 || ev.trigger_seq > max_consumed_seq) {
      max_consumed_seq = ev.trigger_seq;
    }
    if (ev.event_type == "fan_resin") {
      if (const auto enabled = parse_fan_enable_payload(ev.payload); enabled.has_value()) {
        fan_resin_seen = true;
        fan_resin_target = *enabled;
      }
    } else if (ev.event_type == "fan_cf") {
      if (const auto enabled = parse_fan_enable_payload(ev.payload); enabled.has_value()) {
        fan_cf_seen = true;
        fan_cf_target = *enabled;
      }
    } else if (ev.event_type == "heat_resin") {
      if (parse_positive_temp_payload(ev.payload).has_value()) {
        resin_heat = HeatChoice{ev, i};
      }
    } else if (ev.event_type == "heat_cf") {
      if (parse_positive_temp_payload(ev.payload).has_value()) {
        cf_heat = HeatChoice{ev, i};
      }
    }
  }

  if (!resin_heat.has_value() && !cf_heat.has_value()) {
    return plan;
  }

  std::vector<HeatChoice> ordered_heats;
  if (resin_heat.has_value() && cf_heat.has_value()) {
    if (resin_heat->order <= cf_heat->order) {
      ordered_heats.push_back(*resin_heat);
      ordered_heats.push_back(*cf_heat);
    } else {
      ordered_heats.push_back(*cf_heat);
      ordered_heats.push_back(*resin_heat);
    }
  } else if (resin_heat.has_value()) {
    ordered_heats.push_back(*resin_heat);
  } else if (cf_heat.has_value()) {
    ordered_heats.push_back(*cf_heat);
  }

  const bool post_fan_resin = fan_resin_seen ? fan_resin_target : resin_heat.has_value();
  const bool post_fan_cf = fan_cf_seen ? fan_cf_target : cf_heat.has_value();

  plan.active = true;
  plan.consumed_event_count = prefix_count;
  plan.resume_seq = max_consumed_seq + 1u;

  // 1. 启动后先明确关闭两个喷头的风扇，避免升温阶段吹风散热
  plan.steps.push_back(
    StartupPreheatStep{
      StartupEventRecord{"fan_resin", "0", -1, next_synthetic_seq()},
      true
    });
  plan.steps.push_back(
    StartupPreheatStep{
      StartupEventRecord{"fan_cf", "0", -1, next_synthetic_seq()},
      true
    });

  // 2. 按顺序直接下发加热任务；若双喷头同时加热，首路非阻塞下发、次路合流等待双路均达20°C阈值
  if (ordered_heats.size() == 2) {
    StartupEventRecord first_heat = ordered_heats[0].record;
    first_heat.event_type = to_parallel_heat_start_event_type(first_heat.event_type);
    plan.steps.push_back(StartupPreheatStep{first_heat, false});
    plan.steps.push_back(StartupPreheatStep{ordered_heats[1].record, true});
  } else {
    plan.steps.push_back(StartupPreheatStep{ordered_heats[0].record, true});
  }

  // 3. 达到温度阈值后，打开风扇并保持开启
  if (post_fan_resin) {
    plan.steps.push_back(
      StartupPreheatStep{
        StartupEventRecord{"fan_resin", "1", -1, next_synthetic_seq()},
        true
      });
  }
  if (post_fan_cf) {
    plan.steps.push_back(
      StartupPreheatStep{
        StartupEventRecord{"fan_cf", "1", -1, next_synthetic_seq()},
        true
      });
  }

  return plan;
}

}  // namespace rsi_server
