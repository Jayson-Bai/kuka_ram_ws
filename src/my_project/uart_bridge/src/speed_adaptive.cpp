#include "uart_bridge/speed_adaptive.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace uart_bridge
{

namespace
{

constexpr double kPlanEEps = 1e-6;
constexpr double kStationaryCmdDistEps = 1e-4;

}  // namespace

int64_t parse_ipoc_ms(const std::string & ipoc) noexcept
{
  if (ipoc.empty()) {
    return -1;
  }
  int64_t value = 0;
  constexpr int64_t kMaxDiv10 = std::numeric_limits<int64_t>::max() / 10;
  constexpr int64_t kMaxMod10 = std::numeric_limits<int64_t>::max() % 10;
  for (const char ch : ipoc) {
    if (ch < '0' || ch > '9') {
      return -1;
    }
    const int64_t digit = static_cast<int64_t>(ch - '0');
    if (value > kMaxDiv10 || (value == kMaxDiv10 && digit > kMaxMod10)) {
      return -1;
    }
    value = value * 10 + digit;
  }
  return (value > 0) ? value : -1;
}

SpeedAdaptiveFilterMode parse_speed_adaptive_filter_mode(const std::string & value)
{
  if (value == "vec_ema") {
    return SpeedAdaptiveFilterMode::VecEma;
  }
  if (value == "raw_norm") {
    return SpeedAdaptiveFilterMode::RawNorm;
  }
  throw std::invalid_argument("unsupported speed_adaptive_filter_mode: " + value);
}

SpeedAdaptiveStationaryMode parse_speed_adaptive_stationary_mode(const std::string & value)
{
  if (value == "passthrough") {
    return SpeedAdaptiveStationaryMode::Passthrough;
  }
  if (value == "ignore") {
    return SpeedAdaptiveStationaryMode::Ignore;
  }
  throw std::invalid_argument("unsupported speed_adaptive_stationary_e_mode: " + value);
}

const char * speed_adaptive_filter_mode_name(SpeedAdaptiveFilterMode mode) noexcept
{
  switch (mode) {
    case SpeedAdaptiveFilterMode::VecEma:
      return "vec_ema";
    case SpeedAdaptiveFilterMode::RawNorm:
      return "raw_norm";
  }
  return "vec_ema";
}

const char * speed_adaptive_stationary_mode_name(SpeedAdaptiveStationaryMode mode) noexcept
{
  switch (mode) {
    case SpeedAdaptiveStationaryMode::Passthrough:
      return "passthrough";
    case SpeedAdaptiveStationaryMode::Ignore:
      return "ignore";
  }
  return "passthrough";
}

void validate_speed_adaptive_config(const SpeedAdaptiveConfig & cfg)
{
  if (!std::isfinite(cfg.rho_tool1) || !(cfg.rho_tool1 > 0.0) ||
    !std::isfinite(cfg.rho_tool2) || !(cfg.rho_tool2 > 0.0))
  {
    throw std::runtime_error(
            "speed_adaptive_rho_tool1 and speed_adaptive_rho_tool2 must be finite and > 0");
  }
  if (!std::isfinite(cfg.ema_alpha) || !(cfg.ema_alpha > 0.0) || cfg.ema_alpha > 1.0) {
    throw std::runtime_error(
            "speed_adaptive_ema_alpha must be finite and in (0, 1]");
  }
  if (!std::isfinite(cfg.deadband_mm_s) || cfg.deadband_mm_s < 0.0) {
    throw std::runtime_error(
            "speed_adaptive_deadband_mm_s must be finite and >= 0");
  }
  if (!std::isfinite(cfg.max_v_mm_s) || !(cfg.max_v_mm_s > 0.0)) {
    throw std::runtime_error(
            "speed_adaptive_max_v_mm_s must be finite and > 0");
  }
  if (!std::isfinite(cfg.max_v_tool2_mm_s) || cfg.max_v_tool2_mm_s < 0.0) {
    throw std::runtime_error(
            "speed_adaptive_max_v_tool2_mm_s must be finite and >= 0");
  }
  if (!std::isfinite(cfg.dt_max_s) || !(cfg.dt_max_s > 0.0)) {
    throw std::runtime_error(
            "speed_adaptive_dt_max_s must be finite and > 0");
  }
}

SpeedAdaptiveController::SpeedAdaptiveController(const SpeedAdaptiveConfig & cfg) noexcept
: cfg_(cfg)
{
}

const SpeedAdaptiveConfig & SpeedAdaptiveController::config() const noexcept
{
  return cfg_;
}

void SpeedAdaptiveController::invalidate_motion_anchors() noexcept
{
  for (auto & ch : channels_) {
    ch.has_prev_pos = false;
    ch.has_prev_stamp = false;
    ch.last_ipoc = -1;
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
  }
}

void SpeedAdaptiveController::reset() noexcept
{
  channels_.fill(SpeedAdaptiveChannel{});
}

SpeedAdaptiveOutput SpeedAdaptiveController::step(const SpeedAdaptiveInput & in) noexcept
{
  SpeedAdaptiveOutput out{};
  if (in.tool_id != kFiberToolId && in.tool_id != kResinToolId) {
    out.valid_tool = false;
    out.e_abs = in.extrude_abs_plan;
    return out;
  }

  out.valid_tool = true;
  auto & ch = channels_[static_cast<size_t>(in.tool_id)];
  const bool pos_ok =
    in.pos_valid &&
    std::isfinite(in.pos_x) &&
    std::isfinite(in.pos_y) &&
    std::isfinite(in.pos_z);
  const bool cmd_ok =
    std::isfinite(in.cmd_x) &&
    std::isfinite(in.cmd_y) &&
    std::isfinite(in.cmd_z);
  const bool plan_e_ok = std::isfinite(in.extrude_abs_plan);

  // First heartbeat for this tool (or first after extrude_reset): anchor E, cmd, and pose.
  if (!ch.initialised) {
    if (!plan_e_ok) {
      out.e_abs = in.extrude_abs_plan;
      return out;
    }
    ch.e_abs = in.extrude_abs_plan;
    ch.last_plan_e = in.extrude_abs_plan;
    if (cmd_ok) {
      ch.last_cmd_x = in.cmd_x;
      ch.last_cmd_y = in.cmd_y;
      ch.last_cmd_z = in.cmd_z;
      ch.has_prev_cmd = true;
    } else {
      ch.has_prev_cmd = false;
    }
    if (pos_ok) {
      ch.last_pos_x = in.pos_x;
      ch.last_pos_y = in.pos_y;
      ch.last_pos_z = in.pos_z;
      ch.has_prev_pos = true;
    } else {
      ch.has_prev_pos = false;
    }
    ch.last_ipoc = (in.ipoc > 0) ? in.ipoc : -1;
    ch.last_stamp_ns = in.stamp_ns;
    ch.has_prev_stamp = true;
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
    ch.initialised = true;
    out.e_abs = ch.e_abs;
    return out;
  }

  // Prefer KUKA IPOC delta (ms hardware tick); fall back to ROS stamp delta.
  double dt = 0.0;
  if (in.ipoc > 0 && ch.last_ipoc > 0 && in.ipoc > ch.last_ipoc) {
    dt = 0.001 * static_cast<double>(in.ipoc - ch.last_ipoc);
  } else if (ch.has_prev_stamp) {
    dt = static_cast<double>(in.stamp_ns - ch.last_stamp_ns) * 1e-9;
  }
  out.dt_s = dt;

  double ds_plan = 0.0;
  if (ch.has_prev_cmd && cmd_ok) {
    const double dcx = in.cmd_x - ch.last_cmd_x;
    const double dcy = in.cmd_y - ch.last_cmd_y;
    const double dcz = in.cmd_z - ch.last_cmd_z;
    ds_plan = std::sqrt(dcx * dcx + dcy * dcy + dcz * dcz);
  }
  const double d_plan_e = plan_e_ok ? (in.extrude_abs_plan - ch.last_plan_e) : 0.0;
  const bool can_diff = ch.has_prev_pos && pos_ok && (dt > 0.0) && (dt <= cfg_.dt_max_s);

  // Regime classification: normal deposition vs air travel vs stationary prime/retract macro.
  const bool is_print =
    (in.move_type == kMoveTypePrint || in.move_type == kMoveTypePrintFit);
  const bool is_stationary_macro =
    ch.has_prev_cmd && cmd_ok && (ds_plan < kStationaryCmdDistEps) &&
    plan_e_ok && (std::abs(d_plan_e) > kPlanEEps);
  const bool is_passthrough =
    (cfg_.stationary_e_mode == SpeedAdaptiveStationaryMode::Passthrough) &&
    plan_e_ok &&
    (is_stationary_macro ||
    (!is_print && std::abs(d_plan_e) > kPlanEEps) ||
    (is_print && d_plan_e < -kPlanEEps));

  if (is_print && can_diff && !is_stationary_macro) {
    const double vrx = (in.pos_x - ch.last_pos_x) / dt;
    const double vry = (in.pos_y - ch.last_pos_y) / dt;
    const double vrz = (in.pos_z - ch.last_pos_z) / dt;
    out.v_tcp_raw_mm_s = std::sqrt(vrx * vrx + vry * vry + vrz * vrz);

    double vx_f = 0.0;
    double vy_f = 0.0;
    double vz_f = 0.0;
    if (cfg_.filter_mode == SpeedAdaptiveFilterMode::RawNorm) {
      vx_f = vrx;
      vy_f = vry;
      vz_f = vrz;
      ch.vx_filt = vrx;
      ch.vy_filt = vry;
      ch.vz_filt = vrz;
    } else {
      const double a = cfg_.ema_alpha;
      const double one_minus_a = 1.0 - a;
      ch.vx_filt = a * vrx + one_minus_a * ch.vx_filt;
      ch.vy_filt = a * vry + one_minus_a * ch.vy_filt;
      ch.vz_filt = a * vrz + one_minus_a * ch.vz_filt;
      vx_f = ch.vx_filt;
      vy_f = ch.vy_filt;
      vz_f = ch.vz_filt;
    }
    const double max_v =
      (in.tool_id == kResinToolId && cfg_.max_v_tool2_mm_s > 0.0) ?
      cfg_.max_v_tool2_mm_s :
      cfg_.max_v_mm_s;
    const double v_hat = std::min(
      std::sqrt(vx_f * vx_f + vy_f * vy_f + vz_f * vz_f),
      max_v);
    const double v_eff = (v_hat >= cfg_.deadband_mm_s) ? v_hat : 0.0;
    out.v_tcp_filt_mm_s = v_hat;
    out.v_tcp_eff_mm_s = v_eff;
    if (is_passthrough) {
      // Relative delta only — never re-anchor ch.e_abs = in.extrude_abs_plan!
      ch.e_abs += d_plan_e;
    } else {
      const double rho =
        (in.tool_id == kResinToolId) ? cfg_.rho_tool2 : cfg_.rho_tool1;
      ch.e_abs += rho * v_eff * dt;
    }
  } else {
    // Air travel, stationary prime/retract macro, or post-pause recovery tick:
    // clear filter state so travel velocity never bleeds into the next print start.
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
    out.v_tcp_raw_mm_s = 0.0;
    out.v_tcp_filt_mm_s = 0.0;
    out.v_tcp_eff_mm_s = 0.0;
    if (is_passthrough) {
      // Relative delta only — never re-anchor ch.e_abs = in.extrude_abs_plan!
      ch.e_abs += d_plan_e;
    }
  }

  // Refresh per-channel state anchors.
  if (plan_e_ok) {
    ch.last_plan_e = in.extrude_abs_plan;
  }
  if (cmd_ok) {
    ch.last_cmd_x = in.cmd_x;
    ch.last_cmd_y = in.cmd_y;
    ch.last_cmd_z = in.cmd_z;
    ch.has_prev_cmd = true;
  } else {
    ch.has_prev_cmd = false;
  }
  if (pos_ok) {
    ch.last_pos_x = in.pos_x;
    ch.last_pos_y = in.pos_y;
    ch.last_pos_z = in.pos_z;
    ch.has_prev_pos = true;
  } else {
    ch.has_prev_pos = false;
  }
  ch.last_ipoc = (in.ipoc > 0) ? in.ipoc : -1;
  ch.last_stamp_ns = in.stamp_ns;
  ch.has_prev_stamp = true;
  out.e_abs = ch.e_abs;
  return out;
}

}  // namespace uart_bridge
