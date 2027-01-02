#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "uart_bridge/heat_wait_tracker.hpp"

namespace
{

constexpr float kTempEps = 20.0f;

bool within_eps(float current, float target)
{
  return std::abs(current - target) <= kTempEps;
}

}  // namespace

TEST(HeatWaitTrackerTest, ParallelDualHeadWaitsForBothHeadsAndBlocksBeforeBarrier)
{
  uart_bridge::HeatWaitTracker tracker;
  EXPECT_FALSE(tracker.has_active());

  // 首路树脂以并行启动方式登记：即使树脂已是热机(235°C)，在次路到达前也不能提前放行
  tracker.register_parallel_start("heat_resin", 240.0f);
  EXPECT_TRUE(tracker.has_active());
  EXPECT_TRUE(tracker.awaiting_parallel_barrier());
  EXPECT_TRUE(tracker.resin_active());
  EXPECT_FALSE(tracker.cf_active());
  EXPECT_FALSE(tracker.is_ready(
    "heat_resin",
    260.0f, within_eps(255.0f, 260.0f),
    240.0f, within_eps(235.0f, 240.0f)));

  // 次路纤维到达并解除 barrier：现在需要两路同时达到 20°C 阈值
  tracker.register_heat_wait("heat_cf", 260.0f);
  EXPECT_TRUE(tracker.has_active());
  EXPECT_FALSE(tracker.awaiting_parallel_barrier());
  EXPECT_TRUE(tracker.resin_active());
  EXPECT_TRUE(tracker.cf_active());

  // 1. 两头都未达标
  EXPECT_FALSE(tracker.is_ready(
    "heat_cf",
    260.0f, within_eps(120.0f, 260.0f),
    240.0f, within_eps(150.0f, 240.0f)));

  // 2. 仅树脂达标(225°C)，纤维仍在升温(200°C) -> 不能放行
  EXPECT_FALSE(tracker.is_ready(
    "heat_cf",
    260.0f, within_eps(200.0f, 260.0f),
    240.0f, within_eps(225.0f, 240.0f)));

  // 3. 仅纤维达标(245°C)，树脂未达标(200°C) -> 不能放行
  EXPECT_FALSE(tracker.is_ready(
    "heat_cf",
    260.0f, within_eps(245.0f, 260.0f),
    240.0f, within_eps(200.0f, 240.0f)));

  // 4. 低温环境收到开机旧 STAT (target=0, temp=15 -> |15-0| <= 20) -> 目标不匹配，拦截误判
  EXPECT_FALSE(tracker.is_ready(
    "heat_cf",
    0.0f, within_eps(15.0f, 0.0f),
    0.0f, within_eps(15.0f, 0.0f)));

  // 5. 两头目标均已被下位机确认且温度均进入 ±20°C 阈值 -> 放行
  EXPECT_TRUE(tracker.is_ready(
    "heat_cf",
    260.0f, within_eps(240.0f, 260.0f),
    240.0f, within_eps(220.0f, 240.0f)));

  tracker.reset();
  EXPECT_FALSE(tracker.has_active());
}

TEST(HeatWaitTrackerTest, ReverseParallelOrderAlsoRequiresBothHeadsReady)
{
  uart_bridge::HeatWaitTracker tracker;
  tracker.register_parallel_start("heat_cf", 260.0f);
  tracker.register_heat_wait("heat_resin", 240.0f);

  EXPECT_FALSE(tracker.is_ready(
    "heat_resin",
    260.0f, within_eps(210.0f, 260.0f),
    240.0f, within_eps(238.0f, 240.0f)));

  EXPECT_TRUE(tracker.is_ready(
    "heat_resin",
    260.0f, within_eps(242.0f, 260.0f),
    240.0f, within_eps(238.0f, 240.0f)));
}

TEST(HeatWaitTrackerTest, SingleHeadHeatChecksOnlyRequestedHeadAndGuardsStaleTarget)
{
  uart_bridge::HeatWaitTracker tracker;
  tracker.register_heat_wait("heat_resin", 250.0f);

  EXPECT_TRUE(tracker.resin_active());
  EXPECT_FALSE(tracker.cf_active());

  // 纤维仍冷(25°C)不影响单树脂加热达标判定
  EXPECT_TRUE(tracker.is_ready(
    "heat_resin",
    0.0f, false,
    250.0f, within_eps(230.0f, 250.0f)));

  // 收到旧 STAT (target_resin=0, temp=18°C) 不会误判完成
  EXPECT_FALSE(tracker.is_ready(
    "heat_resin",
    0.0f, false,
    0.0f, within_eps(18.0f, 0.0f)));
}
