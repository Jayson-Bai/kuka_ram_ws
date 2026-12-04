#include "uart_bridge/uniform_feedforward.hpp"

#include <cmath>
#include <stdexcept>

namespace uart_bridge
{

namespace
{

constexpr double kPlanEEps = 1e-6;

}  // namespace

void validate_uniform_feedforward_config(const UniformFeedforwardConfig & cfg)
{
  if (!std::isfinite(cfg.rate_tool1_mm_per_s) || !(cfg.rate_tool1_mm_per_s > 0.0) ||
    !std::isfinite(cfg.rate_tool2_mm_per_s) || !(cfg.rate_tool2_mm_per_s > 0.0))
  {
    throw std::runtime_error(
            "uniform_rate_tool1_mm_per_s and uniform_rate_tool2_mm_per_s "
            "must be finite and > 0 when dispatch_policy=uniform_feedforward");
  }
  if (!std::isfinite(cfg.dt_max_s) || !(cfg.dt_max_s > 0.0)) {
    throw std::runtime_error("uniform dt_max_s must be finite and > 0");
  }
}

UniformFeedforwardController::UniformFeedforwardController(
  const UniformFeedforwardConfig & cfg) noexcept
: cfg_(cfg)
{
}

const UniformFeedforwardConfig & UniformFeedforwardController::config() const noexcept
{
  return cfg_;
}

void UniformFeedforwardController::invalidate_time_anchors() noexcept
{
  for (auto & ch : channels_) {
    ch.has_prev_stamp = false;
  }
}

void UniformFeedforwardController::arm_post_reset_barrier(uint32_t trigger_seq) noexcept
{
  post_reset_barrier_active_ = true;
  post_reset_barrier_seq_ = trigger_seq;
}

void UniformFeedforwardController::reset() noexcept
{
  channels_.fill(UniformChannel{});
  post_reset_barrier_active_ = false;
  post_reset_barrier_seq_ = 0;
}

std::optional<double> UniformFeedforwardController::current_e_abs(int32_t tool_id) const noexcept
{
  if (tool_id != kFiberToolId && tool_id != kResinToolId) {
    return std::nullopt;
  }
  const auto & ch = channels_[static_cast<size_t>(tool_id)];
  if (!ch.initialised || !std::isfinite(ch.e_abs)) {
    return std::nullopt;
  }
  return ch.e_abs;
}

UniformFeedforwardOutput UniformFeedforwardController::step(
  const UniformFeedforwardInput & in) noexcept
{
  UniformFeedforwardOutput out{};

  if (post_reset_barrier_active_) {
    if (in.seq_used <= post_reset_barrier_seq_) {
      out.should_forward = false;
      out.e_abs = in.extrude_abs_plan;
      return out;
    }
    post_reset_barrier_active_ = false;
  }

  if (in.tool_id != kFiberToolId && in.tool_id != kResinToolId) {
    out.should_forward = false;
    out.e_abs = in.extrude_abs_plan;
    return out;
  }

  auto & ch = channels_[static_cast<size_t>(in.tool_id)];
  const bool plan_e_ok = std::isfinite(in.extrude_abs_plan);

  // First valid heartbeat for this tool (or first post-reset heartbeat): anchor cleanly.
  if (!ch.initialised) {
    if (!plan_e_ok) {
      out.should_forward = true;
      out.e_abs = in.extrude_abs_plan;
      return out;
    }
    ch.e_abs = in.extrude_abs_plan;
    ch.last_plan_e = in.extrude_abs_plan;
    ch.last_stamp_ns = in.stamp_ns;
    ch.has_prev_stamp = true;
    ch.initialised = true;
    out.should_forward = true;
    out.e_abs = ch.e_abs;
    return out;
  }

  const double d_plan_e = plan_e_ok ? (in.extrude_abs_plan - ch.last_plan_e) : 0.0;
  const double dt = ch.has_prev_stamp ?
    (static_cast<double>(in.stamp_ns - ch.last_stamp_ns) * 1e-9) :
    0.0;
  out.dt_s = dt;

  const bool dt_ok = ch.has_prev_stamp && (dt > 0.0) && (dt <= cfg_.dt_max_s);

  // Always refresh timestamp anchor on every tick (including air travel and gap
  // recovery) so travel/wait durations are never accumulated into the next print step.
  ch.last_stamp_ns = in.stamp_ns;
  ch.has_prev_stamp = true;

  const bool is_print_move =
    (in.move_type == UniformMoveType::kPrint || in.move_type == UniformMoveType::kPrintFit);
  const bool is_retract = plan_e_ok && (d_plan_e < -kPlanEEps);
  const bool is_stationary_or_nonprint_e =
    plan_e_ok && ((!is_print_move || in.cmd_stationary) && std::abs(d_plan_e) > kPlanEEps);

  if (is_retract || is_stationary_or_nonprint_e) {
    // Relative delta only — never re-anchor ch.e_abs = in.extrude_abs_plan!
    ch.e_abs += d_plan_e;
  } else if (is_print_move && !in.cmd_stationary) {
    if (dt_ok) {
      const double rate = (in.tool_id == kResinToolId) ?
        cfg_.rate_tool2_mm_per_s :
        cfg_.rate_tool1_mm_per_s;
      ch.e_abs += rate * dt;
    }
  } else {
    // Air travel (TRAVEL / TRAVEL_FIT / EVENT without explicit E macro) or
    // stationary dwell: freeze ch.e_abs (zero accumulation).
  }

  if (plan_e_ok) {
    ch.last_plan_e = in.extrude_abs_plan;
  }
  out.should_forward = true;
  out.e_abs = ch.e_abs;
  return out;
}

}  // namespace uart_bridge
