#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "uart_bridge/uniform_feedforward.hpp"

namespace
{

constexpr int64_t kTickNs = 4000000LL;  // 4 ms RSI cycle

uart_bridge::UniformFeedforwardInput make_input(
  uint32_t seq_used,
  int32_t tool_id,
  int64_t tick_idx,
  double plan_e,
  uint8_t move_type,
  bool cmd_stationary = false)
{
  uart_bridge::UniformFeedforwardInput in;
  in.seq_used = seq_used;
  in.tool_id = tool_id;
  in.stamp_ns = 1000000000LL + tick_idx * kTickNs;
  in.extrude_abs_plan = plan_e;
  in.move_type = move_type;
  in.cmd_stationary = cmd_stationary;
  return in;
}

TEST(UniformFeedforwardConfig, ValidatesRatesAndDtMax)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  EXPECT_NO_THROW(uart_bridge::validate_uniform_feedforward_config(cfg));

  auto bad_r1 = cfg;
  bad_r1.rate_tool1_mm_per_s = 0.0;
  EXPECT_THROW(uart_bridge::validate_uniform_feedforward_config(bad_r1), std::runtime_error);

  auto bad_r2 = cfg;
  bad_r2.rate_tool2_mm_per_s = -1.0;
  EXPECT_THROW(uart_bridge::validate_uniform_feedforward_config(bad_r2), std::runtime_error);

  auto nan_r1 = cfg;
  nan_r1.rate_tool1_mm_per_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(uart_bridge::validate_uniform_feedforward_config(nan_r1), std::runtime_error);

  auto inf_r2 = cfg;
  inf_r2.rate_tool2_mm_per_s = std::numeric_limits<double>::infinity();
  EXPECT_THROW(uart_bridge::validate_uniform_feedforward_config(inf_r2), std::runtime_error);

  auto bad_dt = cfg;
  bad_dt.dt_max_s = 0.0;
  EXPECT_THROW(uart_bridge::validate_uniform_feedforward_config(bad_dt), std::runtime_error);
}

TEST(UniformFeedforwardController, RejectsInvalidToolIdWithoutMutatingState)
{
  uart_bridge::UniformFeedforwardController ctrl;

  for (int32_t bad_tool : {0, -1, 3}) {
    const auto out = ctrl.step(
      make_input(1, bad_tool, 0, 1.5, uart_bridge::UniformMoveType::kPrint));
    EXPECT_FALSE(out.should_forward);
    EXPECT_FALSE(ctrl.current_e_abs(bad_tool).has_value());
  }
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kFiberToolId).has_value());
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kResinToolId).has_value());
}

TEST(UniformFeedforwardController, AirTravelAndDwellFreezeExtrusionWithoutCatchupJump)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  cfg.rate_tool2_mm_per_s = 3.945;
  uart_bridge::UniformFeedforwardController ctrl(cfg);

  // Anchor Tool 2 at E = 5.0 mm.
  const auto first = ctrl.step(
    make_input(10, uart_bridge::kResinToolId, 0, 5.0, uart_bridge::UniformMoveType::kTravel));
  ASSERT_TRUE(first.should_forward);
  EXPECT_DOUBLE_EQ(first.e_abs, 5.0);

  // 500 ticks (2.0 s) of air travel across TRAVEL, TRAVEL_FIT, and EVENT must freeze E.
  int64_t tick = 1;
  uint32_t seq = 11;
  for (; tick <= 250; ++tick, ++seq) {
    const auto out = ctrl.step(
      make_input(seq, uart_bridge::kResinToolId, tick, 5.0, uart_bridge::UniformMoveType::kTravel));
    EXPECT_TRUE(out.should_forward);
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
  }
  for (; tick <= 500; ++tick, ++seq) {
    const auto out = ctrl.step(
      make_input(
        seq, uart_bridge::kResinToolId, tick, 5.0, uart_bridge::UniformMoveType::kTravelFit));
    EXPECT_TRUE(out.should_forward);
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
  }
  for (int i = 0; i < 10; ++i, ++tick, ++seq) {
    const auto out = ctrl.step(
      make_input(seq, uart_bridge::kResinToolId, tick, 5.0, uart_bridge::UniformMoveType::kEvent));
    EXPECT_TRUE(out.should_forward);
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
  }

  // Stationary dwell tagged PRINT (cmd_stationary = true, d_plan_e == 0) must also freeze E.
  for (int i = 0; i < 10; ++i, ++tick, ++seq) {
    const auto out = ctrl.step(
      make_input(
        seq, uart_bridge::kResinToolId, tick, 5.0, uart_bridge::UniformMoveType::kPrint, true));
    EXPECT_TRUE(out.should_forward);
    EXPECT_DOUBLE_EQ(out.e_abs, 5.0);
  }

  // First active PRINT tick after 2+ s of travel/dwell must add ONLY one 4 ms tick!
  const auto first_print = ctrl.step(
    make_input(
      seq, uart_bridge::kResinToolId, tick, 5.01, uart_bridge::UniformMoveType::kPrint, false));
  EXPECT_TRUE(first_print.should_forward);
  EXPECT_NEAR(first_print.e_abs, 5.0 + 3.945 * 0.004, 1e-12);
}

TEST(UniformFeedforwardController, ActivePrintIntegratesPerToolNominalRatesIndependently)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  cfg.rate_tool1_mm_per_s = 10.0;
  cfg.rate_tool2_mm_per_s = 3.945;
  uart_bridge::UniformFeedforwardController ctrl(cfg);

  // Tool 1 (fiber) anchored at 0.0, then 10 ticks of active PRINT where plan_e slows down.
  ctrl.step(make_input(1, uart_bridge::kFiberToolId, 0, 0.0, uart_bridge::UniformMoveType::kPrint));
  double plan_e1 = 0.0;
  uart_bridge::UniformFeedforwardOutput last1{};
  for (int64_t k = 1; k <= 10; ++k) {
    plan_e1 += 0.02;  // slower than 10 mm/s nominal (0.04 mm/tick)
    last1 = ctrl.step(
      make_input(
        static_cast<uint32_t>(1 + k), uart_bridge::kFiberToolId, k, plan_e1,
        uart_bridge::UniformMoveType::kPrint, false));
  }
  EXPECT_NEAR(last1.e_abs, 10.0 * 0.004 * 10.0, 1e-12);

  // Tool 2 (resin) anchored at 1.0, then 10 ticks of active PRINT_FIT.
  ctrl.step(
    make_input(20, uart_bridge::kResinToolId, 20, 1.0, uart_bridge::UniformMoveType::kPrintFit));
  double plan_e2 = 1.0;
  uart_bridge::UniformFeedforwardOutput last2{};
  for (int64_t k = 1; k <= 10; ++k) {
    plan_e2 += 0.008;  // slower than 3.945 mm/s nominal (0.01578 mm/tick)
    last2 = ctrl.step(
      make_input(
        static_cast<uint32_t>(20 + k), uart_bridge::kResinToolId, 20 + k, plan_e2,
        uart_bridge::UniformMoveType::kPrintFit, false));
  }
  EXPECT_NEAR(last2.e_abs, 1.0 + 3.945 * 0.004 * 10.0, 1e-12);

  // Per-tool tracked targets remain independent for extrude_sync.
  ASSERT_TRUE(ctrl.current_e_abs(uart_bridge::kFiberToolId).has_value());
  ASSERT_TRUE(ctrl.current_e_abs(uart_bridge::kResinToolId).has_value());
  EXPECT_NEAR(*ctrl.current_e_abs(uart_bridge::kFiberToolId), last1.e_abs, 1e-12);
  EXPECT_NEAR(*ctrl.current_e_abs(uart_bridge::kResinToolId), last2.e_abs, 1e-12);
}

TEST(UniformFeedforwardController, StationaryPrimeRetractAndCutLiftPassthroughPreserveDrift)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  cfg.rate_tool2_mm_per_s = 3.945;
  uart_bridge::UniformFeedforwardController ctrl(cfg);

  // Anchor at E = 10.0 mm.
  ctrl.step(
    make_input(1, uart_bridge::kResinToolId, 0, 10.0, uart_bridge::UniformMoveType::kPrint));

  // Active print for 10 ticks at reduced planned speed -> positive drift relative to plan_e.
  double plan_e = 10.0;
  uart_bridge::UniformFeedforwardOutput last{};
  for (int64_t k = 1; k <= 10; ++k) {
    plan_e += 0.005;  // uniform adds 0.01578/tick -> accumulates positive drift
    last = ctrl.step(
      make_input(
        static_cast<uint32_t>(1 + k), uart_bridge::kResinToolId, k, plan_e,
        uart_bridge::UniformMoveType::kPrint, false));
  }
  const double drift_before = last.e_abs - plan_e;
  ASSERT_GT(drift_before, 0.1);

  // Stationary retract (-0.06 mm x 2) passes through relative delta and preserves drift.
  plan_e -= 0.06;
  const auto r1 = ctrl.step(
    make_input(
      12, uart_bridge::kResinToolId, 11, plan_e, uart_bridge::UniformMoveType::kPrint,
      true));
  EXPECT_NEAR(r1.e_abs, last.e_abs - 0.06, 1e-12);
  EXPECT_NEAR(r1.e_abs - plan_e, drift_before, 1e-12);

  plan_e -= 0.06;
  const auto r2 = ctrl.step(
    make_input(
      13, uart_bridge::kResinToolId, 12, plan_e, uart_bridge::UniformMoveType::kPrint,
      true));
  EXPECT_NEAR(r2.e_abs, last.e_abs - 0.12, 1e-12);
  EXPECT_NEAR(r2.e_abs - plan_e, drift_before, 1e-12);

  // Stationary prime (+0.08 mm) passes through relative delta and preserves drift.
  plan_e += 0.08;
  const auto p1 = ctrl.step(
    make_input(
      14, uart_bridge::kResinToolId, 13, plan_e, uart_bridge::UniformMoveType::kPrint,
      true));
  EXPECT_NEAR(p1.e_abs, r2.e_abs + 0.08, 1e-12);
  EXPECT_NEAR(p1.e_abs - plan_e, drift_before, 1e-12);

  // Cut-lift feed on TRAVEL (+0.04 mm x 5 = +0.20 mm) passes through relative delta.
  ctrl.step(
    make_input(100, uart_bridge::kFiberToolId, 100, 0.0, uart_bridge::UniformMoveType::kTravel));
  double cut_e = 0.0;
  uart_bridge::UniformFeedforwardOutput cut_out{};
  for (int64_t k = 1; k <= 5; ++k) {
    cut_e += 0.04;
    cut_out = ctrl.step(
      make_input(
        static_cast<uint32_t>(100 + k), uart_bridge::kFiberToolId, 100 + k, cut_e,
        uart_bridge::UniformMoveType::kTravel, false));
  }
  EXPECT_NEAR(cut_out.e_abs, 0.20, 1e-12);
}

TEST(UniformFeedforwardController, PostResetBarrierDropsStaleHeartbeatsAndReanchorsCleanly)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  cfg.rate_tool2_mm_per_s = 3.945;
  uart_bridge::UniformFeedforwardController ctrl(cfg);

  // Pre-reset state at seq = 999 with E = 172.9101 mm.
  const auto pre = ctrl.step(
    make_input(999, uart_bridge::kResinToolId, 0, 172.9101, uart_bridge::UniformMoveType::kPrint));
  ASSERT_TRUE(pre.should_forward);
  EXPECT_DOUBLE_EQ(pre.e_abs, 172.9101);

  // extrude_reset at trigger_seq = 1000 completes: reset channels and arm barrier.
  ctrl.reset();
  ctrl.arm_post_reset_barrier(1000);
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kResinToolId).has_value());

  // Stale RSI heartbeat(s) from WAIT->RUN boundary with seq <= 1000 and stale E = 172.9101.
  const auto stale1 = ctrl.step(
    make_input(999, uart_bridge::kResinToolId, 1, 172.9101, uart_bridge::UniformMoveType::kPrint));
  EXPECT_FALSE(stale1.should_forward);
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kResinToolId).has_value());

  const auto stale2 = ctrl.step(
    make_input(1000, uart_bridge::kResinToolId, 2, 172.9101, uart_bridge::UniformMoveType::kPrint));
  EXPECT_FALSE(stale2.should_forward);
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kResinToolId).has_value());

  // Time-anchor invalidation during a subsequent blocking event must NOT disarm the barrier.
  ctrl.invalidate_time_anchors();
  const auto stale3 = ctrl.step(
    make_input(999, uart_bridge::kResinToolId, 3, 172.9101, uart_bridge::UniformMoveType::kPrint));
  EXPECT_FALSE(stale3.should_forward);

  // First post-reset trajectory point (seq = 1001 > 1000, E = 0.0) clears barrier and anchors!
  const auto post0 = ctrl.step(
    make_input(1001, uart_bridge::kResinToolId, 4, 0.0, uart_bridge::UniformMoveType::kPrint));
  ASSERT_TRUE(post0.should_forward);
  EXPECT_DOUBLE_EQ(post0.e_abs, 0.0);

  // Next active print tick integrates cleanly from 0.0 (no stale 172.9101 offset!).
  const auto post1 = ctrl.step(
    make_input(1002, uart_bridge::kResinToolId, 5, 0.015, uart_bridge::UniformMoveType::kPrint));
  ASSERT_TRUE(post1.should_forward);
  EXPECT_NEAR(post1.e_abs, 3.945 * 0.004, 1e-12);

  // Full reset (e.g. test-mode RESET) clears any previously armed barrier.
  ctrl.arm_post_reset_barrier(5000);
  ctrl.reset();
  const auto fresh = ctrl.step(
    make_input(1, uart_bridge::kResinToolId, 6, 0.0, uart_bridge::UniformMoveType::kPrint));
  EXPECT_TRUE(fresh.should_forward);
  EXPECT_DOUBLE_EQ(fresh.e_abs, 0.0);
}

TEST(UniformFeedforwardController, PauseLongWaitNonMonotonicDtAndNanAreHandledSafely)
{
  uart_bridge::UniformFeedforwardConfig cfg;
  cfg.rate_tool2_mm_per_s = 3.945;
  cfg.dt_max_s = 0.05;
  uart_bridge::UniformFeedforwardController ctrl(cfg);

  // Anchor at E = 3.817 mm.
  ctrl.step(
    make_input(1, uart_bridge::kResinToolId, 0, 3.817, uart_bridge::UniformMoveType::kPrint));

  // 1) Explicit pause/event wait (107.004 s = 26751 ticks) with anchor invalidation.
  ctrl.invalidate_time_anchors();
  const auto after_wait = ctrl.step(
    make_input(2, uart_bridge::kResinToolId, 26751, 3.817, uart_bridge::UniformMoveType::kPrint));
  EXPECT_TRUE(after_wait.should_forward);
  EXPECT_DOUBLE_EQ(after_wait.e_abs, 3.817);

  // Next 4 ms tick resumes normal integration cleanly.
  const auto resume1 = ctrl.step(
    make_input(3, uart_bridge::kResinToolId, 26752, 3.83, uart_bridge::UniformMoveType::kPrint));
  EXPECT_NEAR(resume1.e_abs, 3.817 + 3.945 * 0.004, 1e-12);

  // 2) Unnotified gap > dt_max_s (100 ms = 25 ticks) must also skip integration and refresh stamp.
  const double before_gap = resume1.e_abs;
  const auto after_gap = ctrl.step(
    make_input(4, uart_bridge::kResinToolId, 26777, 3.83, uart_bridge::UniformMoveType::kPrint));
  EXPECT_DOUBLE_EQ(after_gap.e_abs, before_gap);

  const auto resume2 = ctrl.step(
    make_input(5, uart_bridge::kResinToolId, 26778, 3.84, uart_bridge::UniformMoveType::kPrint));
  EXPECT_NEAR(resume2.e_abs, before_gap + 3.945 * 0.004, 1e-12);

  // 3) Duplicate or backward timestamp (dt <= 0) skips integration cleanly.
  const double before_dup = resume2.e_abs;
  const auto dup = ctrl.step(
    make_input(6, uart_bridge::kResinToolId, 26778, 3.84, uart_bridge::UniformMoveType::kPrint));
  EXPECT_DOUBLE_EQ(dup.e_abs, before_dup);

  const auto back = ctrl.step(
    make_input(7, uart_bridge::kResinToolId, 26777, 3.84, uart_bridge::UniformMoveType::kPrint));
  EXPECT_DOUBLE_EQ(back.e_abs, before_dup);

  // Recovers on next forward tick.
  const auto recovered = ctrl.step(
    make_input(8, uart_bridge::kResinToolId, 26778, 3.85, uart_bridge::UniformMoveType::kPrint));
  EXPECT_NEAR(recovered.e_abs, before_dup + 3.945 * 0.004, 1e-12);

  // 4) Non-finite plan_e on fresh anchor does not poison channel state.
  ctrl.reset();
  const auto nan_anchor = ctrl.step(
    make_input(
      9, uart_bridge::kFiberToolId, 26779,
      std::numeric_limits<double>::quiet_NaN(), uart_bridge::UniformMoveType::kPrint));
  EXPECT_TRUE(nan_anchor.should_forward);
  EXPECT_TRUE(std::isnan(nan_anchor.e_abs));
  EXPECT_FALSE(ctrl.current_e_abs(uart_bridge::kFiberToolId).has_value());
}

}  // namespace
