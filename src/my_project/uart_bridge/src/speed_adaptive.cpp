#include "uart_bridge/speed_adaptive.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uart_bridge
{

namespace
{

constexpr double kPlanEEps = 1e-6;

}  // namespace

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
  const bool plan_e_ok = std::isfinite(in.extrude_abs_plan);

  // First heartbeat for this tool (or first after extrude_reset): anchor E and pose.
  if (!ch.initialised) {
    if (!plan_e_ok) {
      out.e_abs = in.extrude_abs_plan;
      return out;
    }
    ch.e_abs = in.extrude_abs_plan;
    ch.last_plan_e = in.extrude_abs_plan;
    ch.last_stamp_ns = in.stamp_ns;
    ch.has_prev_stamp = true;
    if (pos_ok) {
      ch.last_x = in.pos_x;
      ch.last_y = in.pos_y;
      ch.last_z = in.pos_z;
      ch.has_prev_pos = true;
    } else {
      ch.has_prev_pos = false;
    }
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
    ch.initialised = true;
    out.e_abs = ch.e_abs;
    return out;
  }

  const double d_plan_e = plan_e_ok ? (in.extrude_abs_plan - ch.last_plan_e) : 0.0;
  const double dt = ch.has_prev_stamp ?
    (static_cast<double>(in.stamp_ns - ch.last_stamp_ns) * 1e-9) :
    0.0;
  out.dt_s = dt;

  const bool dt_ok = ch.has_prev_stamp && (dt > 0.0) && (dt <= cfg_.dt_max_s);
  const bool motion_valid = pos_ok && ch.has_prev_pos && dt_ok;

  if (motion_valid) {
    const double vx_raw = (in.pos_x - ch.last_x) / dt;
    const double vy_raw = (in.pos_y - ch.last_y) / dt;
    const double vz_raw = (in.pos_z - ch.last_z) / dt;
    const double v_raw = std::sqrt(vx_raw * vx_raw + vy_raw * vy_raw + vz_raw * vz_raw);
    out.v_tcp_raw_mm_s = v_raw;

    double v_filt = 0.0;
    if (cfg_.filter_mode == SpeedAdaptiveFilterMode::VecEma) {
      const double a = cfg_.ema_alpha;
      const double one_minus_a = 1.0 - a;
      ch.vx_filt = a * vx_raw + one_minus_a * ch.vx_filt;
      ch.vy_filt = a * vy_raw + one_minus_a * ch.vy_filt;
      ch.vz_filt = a * vz_raw + one_minus_a * ch.vz_filt;
      v_filt = std::sqrt(
        ch.vx_filt * ch.vx_filt +
        ch.vy_filt * ch.vy_filt +
        ch.vz_filt * ch.vz_filt);
      if (v_filt > cfg_.max_v_mm_s && v_filt > 0.0) {
        const double clamp_scale = cfg_.max_v_mm_s / v_filt;
        ch.vx_filt *= clamp_scale;
        ch.vy_filt *= clamp_scale;
        ch.vz_filt *= clamp_scale;
        v_filt = cfg_.max_v_mm_s;
      }
    } else {
      ch.vx_filt = vx_raw;
      ch.vy_filt = vy_raw;
      ch.vz_filt = vz_raw;
      v_filt = std::min(v_raw, cfg_.max_v_mm_s);
    }
    out.v_tcp_filt_mm_s = v_filt;
  } else {
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
    out.v_tcp_raw_mm_s = 0.0;
    out.v_tcp_filt_mm_s = 0.0;
  }

  // Always refresh TCP pose and timestamp anchors.
  if (pos_ok) {
    ch.last_x = in.pos_x;
    ch.last_y = in.pos_y;
    ch.last_z = in.pos_z;
    ch.has_prev_pos = true;
  } else {
    ch.has_prev_pos = false;
  }
  ch.last_stamp_ns = in.stamp_ns;
  ch.has_prev_stamp = true;

  // Deposition enable gate & non-motion prime/retract passthrough (relative delta only).
  const bool is_print_move =
    (in.move_type == kMoveTypePrint || in.move_type == kMoveTypePrintFit);
  const bool is_retract = plan_e_ok && (d_plan_e < -kPlanEEps);
  const bool is_stationary_or_nonprint_e =
    plan_e_ok && ((!is_print_move || in.cmd_stationary) && std::abs(d_plan_e) > kPlanEEps);

  if (is_retract || is_stationary_or_nonprint_e) {
    out.v_tcp_eff_mm_s = 0.0;
    if (cfg_.stationary_e_mode == SpeedAdaptiveStationaryMode::Passthrough) {
      // Relative delta only — never re-anchor ch.e_abs = in.extrude_abs_plan!
      ch.e_abs += d_plan_e;
    }
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
  } else if (is_print_move) {
    const double v_eff =
      (motion_valid && out.v_tcp_filt_mm_s >= cfg_.deadband_mm_s) ?
      out.v_tcp_filt_mm_s :
      0.0;
    out.v_tcp_eff_mm_s = v_eff;
    if (motion_valid && v_eff > 0.0) {
      const double rho =
        (in.tool_id == kResinToolId) ? cfg_.rho_tool2 : cfg_.rho_tool1;
      ch.e_abs += rho * v_eff * dt;
    }
  } else {
    // Air travel: hold ch.e_abs constant and clear velocity filter so travel speed
    // does not bleed into the start of the next print segment.
    out.v_tcp_eff_mm_s = 0.0;
    ch.vx_filt = 0.0;
    ch.vy_filt = 0.0;
    ch.vz_filt = 0.0;
  }

  if (plan_e_ok) {
    ch.last_plan_e = in.extrude_abs_plan;
  }
  out.e_abs = ch.e_abs;
  return out;
}

}  // namespace uart_bridge
