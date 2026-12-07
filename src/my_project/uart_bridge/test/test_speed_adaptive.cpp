#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "uart_bridge/speed_adaptive.hpp"

namespace
{

constexpr int64_t kTickNs = 4'000'000LL;  // 4 ms RSI cycle
constexpr int64_t kIpocBaseMs = 100'000LL;

uart_bridge::SpeedAdaptiveInput make_input(
  int32_t tool_id,
  int64_t tick_idx,
  double plan_e,
  double pos_x,
  double pos_y,
  double pos_z,
  uint8_t move_type,
  bool pos_valid = true,
  double cmd_x = std::numeric_limits<double>::quiet_NaN(),
  double cmd_y = std::numeric_limits<double>::quiet_NaN(),
  double cmd_z = std::numeric_limits<double>::quiet_NaN(),
  int64_t ipoc_ms = -2)
{
  uart_bridge::SpeedAdaptiveInput in;
  in.tool_id = tool_id;
  in.ipoc = (ipoc_ms == -2) ? (kIpocBaseMs + tick_idx * 4LL) : ipoc_ms;
  in.stamp_ns = 1'000'000'000LL + tick_idx * kTickNs;
  in.extrude_abs_plan = plan_e;
  in.pos_valid = pos_valid;
  in.pos_x = pos_x;
  in.pos_y = pos_y;
  in.pos_z = pos_z;
  in.cmd_x = std::isfinite(cmd_x) ? cmd_x : pos_x;
  in.cmd_y = std::isfinite(cmd_y) ? cmd_y : pos_y;
  in.cmd_z = std::isfinite(cmd_z) ? cmd_z : pos_z;
  in.move_type = move_type;
  return in;
}

TEST(SpeedAdaptiveConfig, ParsesAndValidatesModesAndV3Defaults)
{
  EXPECT_EQ(uart_bridge::parse_ipoc_ms("100004"), 100004LL);
  EXPECT_EQ(uart_bridge::parse_ipoc_ms("0"), -1LL);
  EXPECT_EQ(uart_bridge::parse_ipoc_ms(""), -1LL);
  EXPECT_EQ(uart_bridge::parse_ipoc_ms("12abc"), -1LL);
  EXPECT_EQ(uart_bridge::parse_ipoc_ms("999999999999999999999999"), -1LL);

  EXPECT_EQ(
    uart_bridge::parse_speed_adaptive_filter_mode("vec_ema"),
    uart_bridge::SpeedAdaptiveFilterMode::VecEma);
  EXPECT_EQ(
    uart_bridge::parse_speed_adaptive_filter_mode("raw_norm"),
    uart_bridge::SpeedAdaptiveFilterMode::RawNorm);
  EXPECT_THROW(
    uart_bridge::parse_speed_adaptive_filter_mode("median"),
    std::invalid_argument);

  EXPECT_EQ(
    uart_bridge::parse_speed_adaptive_stationary_mode("passthrough"),
    uart_bridge::SpeedAdaptiveStationaryMode::Passthrough);
  EXPECT_EQ(
    uart_bridge::parse_speed_adaptive_stationary_mode("ignore"),
    uart_bridge::SpeedAdaptiveStationaryMode::Ignore);
  EXPECT_THROW(
    uart_bridge::parse_speed_adaptive_stationary_mode("bad"),
    std::invalid_argument);

  uart_bridge::SpeedAdaptiveConfig cfg;
  EXPECT_DOUBLE_EQ(cfg.rho_tool1, 1.0);
  EXPECT_DOUBLE_EQ(cfg.rho_tool2, 0.395);
  EXPECT_EQ(cfg.filter_mode, uart_bridge::SpeedAdaptiveFilterMode::VecEma);
  EXPECT_DOUBLE_EQ(cfg.ema_alpha, 0.25);
  EXPECT_DOUBLE_EQ(cfg.deadband_mm_s, 0.8);
  EXPECT_DOUBLE_EQ(cfg.max_v_mm_s, 17.0);
  EXPECT_DOUBLE_EQ(cfg.dt_max_s, 0.05);
  EXPECT_EQ(cfg.stationary_e_mode, uart_bridge::SpeedAdaptiveStationaryMode::Passthrough);
  EXPECT_NO_THROW(uart_bridge::validate_speed_adaptive_config(cfg));

  auto bad_rho = cfg;
  bad_rho.rho_tool1 = 0.0;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(bad_rho), std::runtime_error);

  auto bad_alpha = cfg;
  bad_alpha.ema_alpha = 1.5;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(bad_alpha), std::runtime_error);

  auto bad_db = cfg;
  bad_db.deadband_mm_s = -0.1;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(bad_db), std::runtime_error);

  auto bad_vmax = cfg;
  bad_vmax.max_v_mm_s = 0.0;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(bad_vmax), std::runtime_error);

  auto bad_dt = cfg;
  bad_dt.dt_max_s = -0.01;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(bad_dt), std::runtime_error);
}

TEST(SpeedAdaptiveController, StationaryJitterProducesZeroExtrusionDrift)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.ema_alpha = 0.25;
  cfg.deadband_mm_s = 0.8;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Anchor at E = 12.5 mm.
  const auto first = ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 0, 12.5, 100.0, 200.0, 50.0,
      uart_bridge::kMoveTypePrint, true, 100.0, 200.0, 50.0));
  ASSERT_TRUE(first.valid_tool);
  EXPECT_DOUBLE_EQ(first.e_abs, 12.5);

  // Deterministic pseudo-random ||dp|| = 0.002 mm / 4 ms (0.5 mm/s < 0.8 mm/s deadband).
  uint32_t seed = 0x12345678u;
  auto next_unit = [&seed]() -> double {
      seed = seed * 1664525u + 1013904223u;
      return (static_cast<double>(seed & 0xFFFFu) / 32767.5) - 1.0;
    };
  double x = 100.0, y = 200.0, z = 50.0;
  for (int64_t k = 1; k <= 1000; ++k) {
    double dx = next_unit();
    double dy = next_unit();
    double dz = next_unit();
    const double norm = std::sqrt(dx * dx + dy * dy + dz * dz) + 1e-12;
    x = 100.0 + (dx / norm) * 0.001;
    y = 200.0 + (dy / norm) * 0.001;
    z = 50.0 + (dz / norm) * 0.001;
    const auto out = ctrl.step(
      make_input(
        uart_bridge::kResinToolId, k, 12.5, x, y, z,
        uart_bridge::kMoveTypePrint, true, 100.0, 200.0, 50.0));
    EXPECT_DOUBLE_EQ(out.v_tcp_eff_mm_s, 0.0);
    EXPECT_DOUBLE_EQ(out.e_abs, 12.5);
  }
}

TEST(SpeedAdaptiveController, ConstantSpeedConvergesToExactPerTickIncrementForBothTools)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.rho_tool1 = 1.0;
  cfg.rho_tool2 = 0.395;
  cfg.ema_alpha = 0.25;
  cfg.deadband_mm_s = 0.8;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Tool 1 (fiber): 10 mm/s => 0.04 mm / 4 ms => converges to 0.040 mm/tick.
  // Intentionally add +/- 0.5 ms ROS stamp jitter to verify exact IPOC 4 ms precedence.
  double prev_e1 = 0.0;
  double last_de1 = 0.0;
  for (int64_t k = 0; k <= 80; ++k) {
    const double x = k * 0.04;
    auto in = make_input(
      uart_bridge::kFiberToolId, k, x, x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, x, 0.0, 0.0);
    in.stamp_ns += (k % 2 == 0) ? 500'000LL : -500'000LL;
    const auto out = ctrl.step(in);
    if (k > 0) {
      EXPECT_DOUBLE_EQ(out.dt_s, 0.004);
      last_de1 = out.e_abs - prev_e1;
    }
    prev_e1 = out.e_abs;
  }
  EXPECT_NEAR(last_de1, 0.040, 1e-6);

  // Tool 2 (resin): 10 mm/s along PRINT_FIT => 0.395 * 10 * 0.004 = 0.0158 mm/tick.
  double prev_e2 = 0.0;
  double last_de2 = 0.0;
  for (int64_t k = 0; k <= 80; ++k) {
    const double y = k * 0.04;
    const auto out = ctrl.step(
      make_input(
        uart_bridge::kResinToolId, k, 0.395 * y, 0.0, y, 0.0,
        uart_bridge::kMoveTypePrintFit, true, 0.0, y, 0.0));
    if (k > 0) {
      last_de2 = out.e_abs - prev_e2;
    }
    prev_e2 = out.e_abs;
  }
  EXPECT_NEAR(last_de2, 0.0158, 1e-6);
}

TEST(SpeedAdaptiveController, AirTravelFreezesExtrusionAndClearsFilterBleed)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Anchor at E = 5.0 mm.
  ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 0, 5.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypeTravel));

  // 20 mm/s air travel (0.08 mm / 4 ms) for 30 ticks across TRAVEL and TRAVEL_FIT.
  double x = 0.0;
  for (int64_t k = 1; k <= 30; ++k) {
    x += 0.08;
    const uint8_t mt = (k <= 15) ? uart_bridge::kMoveTypeTravel : uart_bridge::kMoveTypeTravelFit;
    const auto out = ctrl.step(
      make_input(uart_bridge::kResinToolId, k, 5.0, x, 0.0, 0.0, mt));
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
    EXPECT_DOUBLE_EQ(out.v_tcp_filt_mm_s, 0.0);
    EXPECT_DOUBLE_EQ(out.v_tcp_eff_mm_s, 0.0);
  }

  // First tick of PRINT at rest must NOT inherit residual 20 mm/s from travel.
  const auto first_print = ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 31, 5.0, x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(first_print.v_tcp_filt_mm_s, 0.0);
  EXPECT_DOUBLE_EQ(first_print.v_tcp_eff_mm_s, 0.0);
  EXPECT_DOUBLE_EQ(first_print.e_abs, 5.0);
}

TEST(SpeedAdaptiveController, StationaryPrimeAndRetractPassthroughPreservesExactDrift)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.rho_tool1 = 1.0;
  cfg.filter_mode = uart_bridge::SpeedAdaptiveFilterMode::RawNorm;
  cfg.deadband_mm_s = 0.8;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Anchor at E = 10.0, cmd = (0, 0, 0), pos = (0, 0, 0).
  ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 10.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint));

  // Create an exact +0.12 mm accumulated drift:
  // 3 ticks where TCP moves at 15 mm/s (+0.06 mm/tick) while plan_e grows +0.02 mm/tick
  // => each tick adds +0.04 mm drift => total drift = +0.12 mm.
  double pos_x = 0.0;
  double cmd_x = 0.0;
  double plan_e = 10.0;
  uart_bridge::SpeedAdaptiveOutput last{};
  for (int64_t k = 1; k <= 3; ++k) {
    pos_x += 0.06;
    cmd_x += 0.02;
    plan_e += 0.02;
    last = ctrl.step(
      make_input(
        uart_bridge::kFiberToolId, k, plan_e, pos_x, 0.0, 0.0,
        uart_bridge::kMoveTypePrint, true, cmd_x, 0.0, 0.0));
  }
  const double drift_before = last.e_abs - plan_e;
  ASSERT_NEAR(drift_before, 0.12, 1e-12);

  // Stationary prime macro: move_type = PRINT, ds_plan == 0 (unchanged cmd_x/y/z),
  // d_plan_e == +0.5 mm. Must add ONLY +0.5 mm and preserve the +0.12 mm drift!
  plan_e += 0.5;
  const auto prime = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 4, plan_e, pos_x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, cmd_x, 0.0, 0.0));
  EXPECT_NEAR(prime.e_abs, last.e_abs + 0.5, 1e-12);
  EXPECT_NEAR(prime.e_abs - plan_e, 0.12, 1e-12);

  // Stationary retract macro: ds_plan == 0, d_plan_e == -0.25 mm. Drift stays +0.12 mm.
  plan_e -= 0.25;
  const auto retract = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 5, plan_e, pos_x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, cmd_x, 0.0, 0.0));
  EXPECT_NEAR(retract.e_abs, prime.e_abs - 0.25, 1e-12);
  EXPECT_NEAR(retract.e_abs - plan_e, 0.12, 1e-12);
}

TEST(SpeedAdaptiveController, CutLiftFeedOnTravelPassesThroughAndIgnoreModeSuppressesIt)
{
  uart_bridge::SpeedAdaptiveConfig pass_cfg;
  pass_cfg.stationary_e_mode = uart_bridge::SpeedAdaptiveStationaryMode::Passthrough;
  uart_bridge::SpeedAdaptiveController pass_ctrl(pass_cfg);

  pass_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 0.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypeTravel));
  const auto cut_step = pass_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 1, 0.04, 0.0, 0.0, 0.04,
      uart_bridge::kMoveTypeTravel));
  EXPECT_NEAR(cut_step.e_abs, 0.04, 1e-12);

  uart_bridge::SpeedAdaptiveConfig ignore_cfg;
  ignore_cfg.stationary_e_mode = uart_bridge::SpeedAdaptiveStationaryMode::Ignore;
  uart_bridge::SpeedAdaptiveController ignore_ctrl(ignore_cfg);

  ignore_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 0.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypeTravel));
  const auto ignored = ignore_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 1, 0.04, 0.0, 0.0, 0.04,
      uart_bridge::kMoveTypeTravel));
  EXPECT_DOUBLE_EQ(ignored.e_abs, 0.0);
}

TEST(SpeedAdaptiveController, SpikeClampedTo17MmSAndScalarClampMatchesOfflineReplay)
{
  // 1) RawNorm: single-tick 40 mm/s jump (0.16 mm in 4 ms) clamped to 17.0 mm/s => <= 0.068 mm.
  uart_bridge::SpeedAdaptiveConfig raw_cfg;
  raw_cfg.filter_mode = uart_bridge::SpeedAdaptiveFilterMode::RawNorm;
  uart_bridge::SpeedAdaptiveController raw_ctrl(raw_cfg);
  ASSERT_DOUBLE_EQ(raw_ctrl.config().max_v_mm_s, 17.0);

  raw_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 1.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint));
  const auto raw_spike = raw_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 1, 1.04, 0.16, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 0.04, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(raw_spike.v_tcp_filt_mm_s, 17.0);
  EXPECT_NEAR(raw_spike.e_abs - 1.0, 0.068, 1e-12);

  // 2) VecEma (default): cruise at 10 mm/s, then single-tick 40 mm/s jump:
  //    vx_filt = 0.25 * 40 + 0.75 * 10 = 17.5 mm/s -> scalar v_hat clamped to 17.0 mm/s
  //    => increment = 1.0 * 17.0 * 0.004 = 0.068 mm.
  //    Next tick at 10 mm/s must use unclamped EMA state:
  //    vx_filt = 0.25 * 10 + 0.75 * 17.5 = 15.625 mm/s (bit-exact with offline replay!).
  uart_bridge::SpeedAdaptiveConfig ema_cfg;
  uart_bridge::SpeedAdaptiveController ema_ctrl(ema_cfg);

  double x = 0.0;
  double plan_e = 0.0;
  uart_bridge::SpeedAdaptiveOutput prev{};
  for (int64_t k = 0; k <= 100; ++k) {
    if (k > 0) {
      x += 0.04;
      plan_e += 0.04;
    }
    prev = ema_ctrl.step(
      make_input(
        uart_bridge::kFiberToolId, k, plan_e, x, 0.0, 0.0,
        uart_bridge::kMoveTypePrint, true, x, 0.0, 0.0));
  }
  const double e_before_spike = prev.e_abs;
  x += 0.16;  // 40 mm/s jump
  plan_e += 0.04;
  const auto ema_spike = ema_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 101, plan_e, x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, x, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(ema_spike.v_tcp_filt_mm_s, 17.0);
  EXPECT_LE(ema_spike.e_abs - e_before_spike, 0.068 + 1e-12);
  EXPECT_NEAR(ema_spike.e_abs - e_before_spike, 0.068, 1e-12);

  x += 0.04;  // back to 10 mm/s
  plan_e += 0.04;
  const auto ema_next = ema_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 102, plan_e, x, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, x, 0.0, 0.0));
  EXPECT_NEAR(ema_next.v_tcp_filt_mm_s, 15.625, 1e-6);
}

TEST(SpeedAdaptiveController, ResetAndPauseRecoveryAndStampFallbackAndInvalidPos)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.max_v_mm_s = 17.0;
  cfg.dt_max_s = 0.05;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Invalid tool id rejected cleanly.
  const auto bad_tool = ctrl.step(
    make_input(0, 0, 1.0, 0.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_FALSE(bad_tool.valid_tool);

  // Anchor Tool 1 at E = 2.0 with invalid IPOC (-1) to exercise ROS stamp fallback.
  ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 2.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 0.0, 0.0, 0.0, -1));

  // Large single-tick jump clamped to 17.0 mm/s via ROS stamp fallback (4 ms).
  const auto spike = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 1, 2.04, 10.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 0.04, 0.0, 0.0, -1));
  EXPECT_DOUBLE_EQ(spike.v_tcp_filt_mm_s, 17.0);
  EXPECT_NEAR(spike.e_abs, 2.0 + 1.0 * 17.0 * 0.004, 1e-9);

  // Pause invalidates motion anchors: large jump across pause produces zero integration,
  // while preserving ch.e_abs.
  const double before_pause = spike.e_abs;
  ctrl.invalidate_motion_anchors();
  const auto after_pause = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 2, 2.04, 50.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 50.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(after_pause.e_abs, before_pause);
  EXPECT_DOUBLE_EQ(after_pause.v_tcp_eff_mm_s, 0.0);

  // dt > dt_max_s (100 ms gap = 25 ticks) refreshes anchor without integrating across the gap.
  const auto after_gap = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 27, 2.04, 90.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 90.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(after_gap.e_abs, before_pause);

  // Invalid pos_valid skips integration cleanly without NaN.
  const auto bad_pos = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 28, 2.04,
      std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0,
      uart_bridge::kMoveTypePrint, false, 90.04, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(bad_pos.e_abs, before_pause);
  EXPECT_TRUE(std::isfinite(bad_pos.e_abs));

  // extrude_reset clears channel and re-anchors cleanly on the next first heartbeat.
  ctrl.reset();
  const auto after_reset = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 29, 0.0, 90.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint, true, 90.0, 0.0, 0.0));
  EXPECT_DOUBLE_EQ(after_reset.e_abs, 0.0);
}

TEST(SpeedAdaptiveTest, PerToolResinMaxVClampsIndependentlyOfFiber) {
  uart_bridge::SpeedAdaptiveConfig cfg{};
  cfg.filter_mode = uart_bridge::SpeedAdaptiveFilterMode::RawNorm;
  cfg.rho_tool1 = 1.0;
  cfg.rho_tool2 = 0.395;
  cfg.max_v_mm_s = 17.0;
  cfg.max_v_tool2_mm_s = 34.0;
  EXPECT_NO_THROW(uart_bridge::validate_speed_adaptive_config(cfg));

  uart_bridge::SpeedAdaptiveController ctrl(cfg);
  // Seed resin and fiber at origin.
  ctrl.step(make_input(
      uart_bridge::kResinToolId, 1, 0.0, 0.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  ctrl.step(make_input(
      uart_bridge::kFiberToolId, 1, 0.0, 0.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));

  // 20 mm/s step (0.08 mm / 4 ms): resin passes unclamped, fiber clamps to 17 mm/s.
  const auto r20 = ctrl.step(
    make_input(uart_bridge::kResinToolId, 2, 0.0, 0.08, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  const auto f20 = ctrl.step(
    make_input(uart_bridge::kFiberToolId, 2, 0.0, 0.08, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_NEAR(r20.v_tcp_eff_mm_s, 20.0, 1e-6);
  EXPECT_NEAR(r20.e_abs, 0.395 * 20.0 * 0.004, 1e-9);
  EXPECT_NEAR(f20.v_tcp_eff_mm_s, 17.0, 1e-6);
  EXPECT_NEAR(f20.e_abs, 1.0 * 17.0 * 0.004, 1e-9);

  // 50 mm/s spike (0.20 mm / 4 ms): resin clamps to 34 mm/s.
  const auto r50 = ctrl.step(
    make_input(uart_bridge::kResinToolId, 3, 0.0, 0.28, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_NEAR(r50.v_tcp_eff_mm_s, 34.0, 1e-6);

  // Negative resin clamp must be rejected.
  cfg.max_v_tool2_mm_s = -1.0;
  EXPECT_THROW(uart_bridge::validate_speed_adaptive_config(cfg), std::runtime_error);

  // Zero resin clamp inherits max_v_mm_s for backward compatibility.
  cfg.max_v_tool2_mm_s = 0.0;
  uart_bridge::SpeedAdaptiveController inherit_ctrl(cfg);
  inherit_ctrl.step(make_input(
      uart_bridge::kResinToolId, 1, 0.0, 0.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  const auto r_inh = inherit_ctrl.step(
    make_input(uart_bridge::kResinToolId, 2, 0.0, 0.08, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_NEAR(r_inh.v_tcp_eff_mm_s, 17.0, 1e-6);
}

}  // namespace
