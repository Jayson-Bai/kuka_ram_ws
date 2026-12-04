#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "uart_bridge/speed_adaptive.hpp"

namespace
{

constexpr int64_t kTickNs = 4'000'000LL;  // 4 ms RSI cycle

uart_bridge::SpeedAdaptiveInput make_input(
  int32_t tool_id,
  int64_t tick_idx,
  double plan_e,
  double x,
  double y,
  double z,
  uint8_t move_type,
  bool pos_valid = true,
  bool cmd_stationary = false)
{
  uart_bridge::SpeedAdaptiveInput in;
  in.tool_id = tool_id;
  in.stamp_ns = 1'000'000'000LL + tick_idx * kTickNs;
  in.extrude_abs_plan = plan_e;
  in.pos_valid = pos_valid;
  in.pos_x = x;
  in.pos_y = y;
  in.pos_z = z;
  in.move_type = move_type;
  in.cmd_stationary = cmd_stationary;
  return in;
}

TEST(SpeedAdaptiveConfig, ParsesAndValidatesModes)
{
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
      uart_bridge::kMoveTypePrint));
  ASSERT_TRUE(first.valid_tool);
  EXPECT_DOUBLE_EQ(first.e_abs, 12.5);

  // Deterministic pseudo-random +/- 0.002 mm / 4 ms (0.5 mm/s) isotropic jitter over 1000 ticks.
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
      make_input(uart_bridge::kResinToolId, k, 12.5, x, y, z, uart_bridge::kMoveTypePrint));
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
  double prev_e1 = 0.0;
  double last_de1 = 0.0;
  for (int64_t k = 0; k <= 80; ++k) {
    const double x = k * 0.04;
    const auto out = ctrl.step(
      make_input(uart_bridge::kFiberToolId, k, 0.0, x, 0.0, 0.0, uart_bridge::kMoveTypePrint));
    if (k > 0) {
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
      make_input(uart_bridge::kResinToolId, k, 0.0, 0.0, y, 0.0, uart_bridge::kMoveTypePrintFit));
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
    const auto out = ctrl.step(make_input(uart_bridge::kResinToolId, k, 5.0, x, 0.0, 0.0, mt));
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
    EXPECT_DOUBLE_EQ(out.v_tcp_eff_mm_s, 0.0);
  }

  // First tick of PRINT at rest must NOT inherit residual 20 mm/s from travel.
  const auto first_print = ctrl.step(
    make_input(uart_bridge::kResinToolId, 31, 5.0, x, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(first_print.v_tcp_filt_mm_s, 0.0);
  EXPECT_DOUBLE_EQ(first_print.v_tcp_eff_mm_s, 0.0);
  EXPECT_DOUBLE_EQ(first_print.e_abs, 5.0);
}

TEST(SpeedAdaptiveController, StationaryPrimeAndRetractPassthroughPreservesAccumulatedDrift)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.rho_tool2 = 0.395;
  cfg.ema_alpha = 0.25;
  cfg.deadband_mm_s = 0.8;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Anchor at E = 10.0.
  ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 0, 10.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint));

  // Active print for 10 ticks where plan E grows faster than speed-adaptive E (creating drift).
  double x = 0.0;
  double plan_e = 10.0;
  uart_bridge::SpeedAdaptiveOutput last{};
  for (int64_t k = 1; k <= 10; ++k) {
    x += 0.04;         // 10 mm/s
    plan_e += 0.05;    // intentionally divergent from speed_adaptive (~0.0158/tick)
    last = ctrl.step(
      make_input(uart_bridge::kResinToolId, k, plan_e, x, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  }
  const double drift_before = last.e_abs - plan_e;
  ASSERT_LT(drift_before, -0.3);

  // Stationary retract (-0.12 mm over 2 ticks) while move_type == PRINT, cmd_stationary == true.
  plan_e -= 0.06;
  auto r1 = ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 11, plan_e, x, 0.0, 0.0, uart_bridge::kMoveTypePrint,
      true, true));
  EXPECT_NEAR(r1.e_abs, last.e_abs - 0.06, 1e-12);
  // Anti-cheat: drift relative to plan_e MUST be preserved (never re-anchored!).
  EXPECT_NEAR(r1.e_abs - plan_e, drift_before, 1e-12);

  plan_e -= 0.06;
  auto r2 = ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 12, plan_e, x, 0.0, 0.0, uart_bridge::kMoveTypePrint,
      true, true));
  EXPECT_NEAR(r2.e_abs, last.e_abs - 0.12, 1e-12);
  EXPECT_NEAR(r2.e_abs - plan_e, drift_before, 1e-12);

  // Stationary prime (+0.08 mm) while move_type == PRINT, cmd_stationary == true.
  plan_e += 0.08;
  auto p1 = ctrl.step(
    make_input(
      uart_bridge::kResinToolId, 13, plan_e, x, 0.0, 0.0, uart_bridge::kMoveTypePrint,
      true, true));
  EXPECT_NEAR(p1.e_abs, r2.e_abs + 0.08, 1e-12);
  EXPECT_NEAR(p1.e_abs - plan_e, drift_before, 1e-12);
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
    make_input(uart_bridge::kFiberToolId, 1, 0.04, 0.0, 0.0, 0.04, uart_bridge::kMoveTypeTravel));
  EXPECT_NEAR(cut_step.e_abs, 0.04, 1e-12);

  uart_bridge::SpeedAdaptiveConfig ignore_cfg;
  ignore_cfg.stationary_e_mode = uart_bridge::SpeedAdaptiveStationaryMode::Ignore;
  uart_bridge::SpeedAdaptiveController ignore_ctrl(ignore_cfg);

  ignore_ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 0.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypeTravel));
  const auto ignored = ignore_ctrl.step(
    make_input(uart_bridge::kFiberToolId, 1, 0.04, 0.0, 0.0, 0.04, uart_bridge::kMoveTypeTravel));
  EXPECT_DOUBLE_EQ(ignored.e_abs, 0.0);
}

TEST(SpeedAdaptiveController, ResetAndPauseRecoveryAndClampingAndInvalidPos)
{
  uart_bridge::SpeedAdaptiveConfig cfg;
  cfg.max_v_mm_s = 30.0;
  cfg.dt_max_s = 0.05;
  uart_bridge::SpeedAdaptiveController ctrl(cfg);

  // Invalid tool id rejected cleanly.
  const auto bad_tool = ctrl.step(
    make_input(0, 0, 1.0, 0.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_FALSE(bad_tool.valid_tool);

  // Anchor Tool 1 at E = 2.0.
  ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 0, 2.0, 0.0, 0.0, 0.0,
      uart_bridge::kMoveTypePrint));

  // Single-tick spike (10 mm in 4 ms = 2500 mm/s) clamped to max_v_mm_s = 30 mm/s.
  const auto spike = ctrl.step(
    make_input(uart_bridge::kFiberToolId, 1, 2.0, 10.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(spike.v_tcp_filt_mm_s, 30.0);
  EXPECT_NEAR(spike.e_abs, 2.0 + 1.0 * 30.0 * 0.004, 1e-9);

  // Pause invalidates motion anchors: large jump across pause produces zero integration.
  const double before_pause = spike.e_abs;
  ctrl.invalidate_motion_anchors();
  const auto after_pause = ctrl.step(
    make_input(uart_bridge::kFiberToolId, 2, 2.0, 50.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(after_pause.e_abs, before_pause);
  EXPECT_DOUBLE_EQ(after_pause.v_tcp_eff_mm_s, 0.0);

  // dt > dt_max_s (100 ms gap = 25 ticks) refreshes anchor without integrating across the gap.
  const auto after_gap = ctrl.step(
    make_input(uart_bridge::kFiberToolId, 27, 2.0, 90.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(after_gap.e_abs, before_pause);

  // Invalid pos_valid skips integration cleanly without NaN.
  const auto bad_pos = ctrl.step(
    make_input(
      uart_bridge::kFiberToolId, 28, 2.0,
      std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0,
      uart_bridge::kMoveTypePrint, false));
  EXPECT_DOUBLE_EQ(bad_pos.e_abs, before_pause);
  EXPECT_TRUE(std::isfinite(bad_pos.e_abs));

  // extrude_reset clears channel and re-anchors to new hb.extrude_abs = 0.0.
  ctrl.reset();
  const auto after_reset = ctrl.step(
    make_input(uart_bridge::kFiberToolId, 29, 0.0, 90.0, 0.0, 0.0, uart_bridge::kMoveTypePrint));
  EXPECT_DOUBLE_EQ(after_reset.e_abs, 0.0);
}

}  // namespace
