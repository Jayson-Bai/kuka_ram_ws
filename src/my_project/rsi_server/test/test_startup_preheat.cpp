#include <gtest/gtest.h>

#include <cstdint>
#include <deque>
#include <limits>

#include "rsi_server/startup_preheat.hpp"

namespace
{

using rsi_server::StartupEventRecord;
using rsi_server::build_startup_preheat_plan;

std::function<uint32_t()> make_seq_gen(uint32_t base = 0xF0000000u)
{
  return [seq = base]() mutable {
           ++seq;
           return seq;
         };
}

}  // namespace

TEST(StartupPreheatTest, DualHeadStandardInjectedOrderClosesFansHeatsInParallelThenOpensFans)
{
  std::deque<StartupEventRecord> queue{
    {"fan_resin", "1", 0, 0},
    {"fan_cf", "1", 1, 1},
    {"heat_resin", "240.0", 2, 2},
    {"heat_cf", "260.0", 3, 3},
    {"extrude_reset", "2", 4, 4},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 5, seq_gen);

  ASSERT_TRUE(plan.active);
  EXPECT_EQ(plan.consumed_event_count, 4u);
  EXPECT_EQ(plan.resume_seq, 4u);
  ASSERT_EQ(plan.steps.size(), 6u);

  // 1. 先明确关闭两个喷头风扇
  EXPECT_EQ(plan.steps[0].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[0].event.payload, "0");
  EXPECT_TRUE(plan.steps[0].wait_for_ready);
  EXPECT_EQ(plan.steps[0].event.trigger_seq, 0xF0000001u);

  EXPECT_EQ(plan.steps[1].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[1].event.payload, "0");
  EXPECT_TRUE(plan.steps[1].wait_for_ready);
  EXPECT_EQ(plan.steps[1].event.trigger_seq, 0xF0000002u);

  // 2. 按顺序下发树脂和纤维加热：首路非阻塞立即下发，次路合流等待双头达温
  EXPECT_EQ(plan.steps[2].event.event_type, "heat_resin_start");
  EXPECT_EQ(plan.steps[2].event.payload, "240.0");
  EXPECT_FALSE(plan.steps[2].wait_for_ready);
  EXPECT_EQ(plan.steps[2].event.trigger_seq, 2u);

  EXPECT_EQ(plan.steps[3].event.event_type, "heat_cf");
  EXPECT_EQ(plan.steps[3].event.payload, "260.0");
  EXPECT_TRUE(plan.steps[3].wait_for_ready);
  EXPECT_EQ(plan.steps[3].event.trigger_seq, 3u);

  // 3. 达到阈值后打开两个风扇
  EXPECT_EQ(plan.steps[4].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[4].event.payload, "1");
  EXPECT_TRUE(plan.steps[4].wait_for_ready);
  EXPECT_EQ(plan.steps[4].event.trigger_seq, 0xF0000003u);

  EXPECT_EQ(plan.steps[5].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[5].event.payload, "1");
  EXPECT_TRUE(plan.steps[5].wait_for_ready);
  EXPECT_EQ(plan.steps[5].event.trigger_seq, 0xF0000004u);
}

TEST(StartupPreheatTest, DualHeadReverseHeatOrderPreservesDispatchOrder)
{
  std::deque<StartupEventRecord> queue{
    {"fan_cf", "1", 0, 0},
    {"fan_resin", "1", 1, 1},
    {"heat_cf", "260.0", 2, 2},
    {"heat_resin", "240.0", 3, 3},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 4, seq_gen);

  ASSERT_TRUE(plan.active);
  ASSERT_EQ(plan.steps.size(), 6u);
  EXPECT_EQ(plan.steps[2].event.event_type, "heat_cf_start");
  EXPECT_EQ(plan.steps[2].event.payload, "260.0");
  EXPECT_FALSE(plan.steps[2].wait_for_ready);
  EXPECT_EQ(plan.steps[3].event.event_type, "heat_resin");
  EXPECT_EQ(plan.steps[3].event.payload, "240.0");
  EXPECT_TRUE(plan.steps[3].wait_for_ready);
}

TEST(StartupPreheatTest, SingleResinJobStillClosesBothFansAndReopensOnlyResinFan)
{
  std::deque<StartupEventRecord> queue{
    {"fan_resin", "1", 0, 0},
    {"heat_resin", "250.0", 1, 1},
    {"extrude_reset", "2", 2, 1003},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 2, seq_gen);

  ASSERT_TRUE(plan.active);
  EXPECT_EQ(plan.consumed_event_count, 2u);
  EXPECT_EQ(plan.resume_seq, 2u);
  ASSERT_EQ(plan.steps.size(), 4u);

  EXPECT_EQ(plan.steps[0].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[0].event.payload, "0");
  EXPECT_EQ(plan.steps[1].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[1].event.payload, "0");
  EXPECT_EQ(plan.steps[2].event.event_type, "heat_resin");
  EXPECT_EQ(plan.steps[2].event.payload, "250.0");
  EXPECT_TRUE(plan.steps[2].wait_for_ready);
  EXPECT_EQ(plan.steps[3].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[3].event.payload, "1");
}

TEST(StartupPreheatTest, SingleFiberJobStillClosesBothFansAndReopensOnlyFiberFan)
{
  std::deque<StartupEventRecord> queue{
    {"fan_cf", "1", 0, 0},
    {"heat_cf", "260.0", 1, 1},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 2, seq_gen);

  ASSERT_TRUE(plan.active);
  ASSERT_EQ(plan.steps.size(), 4u);
  EXPECT_EQ(plan.steps[0].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[0].event.payload, "0");
  EXPECT_EQ(plan.steps[1].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[1].event.payload, "0");
  EXPECT_EQ(plan.steps[2].event.event_type, "heat_cf");
  EXPECT_EQ(plan.steps[2].event.payload, "260.0");
  EXPECT_TRUE(plan.steps[2].wait_for_ready);
  EXPECT_EQ(plan.steps[3].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[3].event.payload, "1");
}

TEST(StartupPreheatTest, RespectsExplicitDisabledFanInSourceJob)
{
  std::deque<StartupEventRecord> queue{
    {"fan_resin", "1", 0, 0},
    {"fan_cf", "0", 1, 1},
    {"heat_resin", "240.0", 2, 2},
    {"heat_cf", "260.0", 3, 3},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 4, seq_gen);

  ASSERT_TRUE(plan.active);
  ASSERT_EQ(plan.steps.size(), 5u);
  EXPECT_EQ(plan.steps[4].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[4].event.payload, "1");
}

TEST(StartupPreheatTest, HeatOnlyStartupEventsStillTurnOnFansAfterThreshold)
{
  std::deque<StartupEventRecord> queue{
    {"heat_resin", "240.0", 0, 0},
    {"heat_cf", "260.0", 1, 1},
  };

  auto seq_gen = make_seq_gen();
  const auto plan = build_startup_preheat_plan(queue, 2, seq_gen);

  ASSERT_TRUE(plan.active);
  ASSERT_EQ(plan.steps.size(), 6u);
  EXPECT_EQ(plan.steps[0].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[0].event.payload, "0");
  EXPECT_EQ(plan.steps[1].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[1].event.payload, "0");
  EXPECT_EQ(plan.steps[2].event.event_type, "heat_resin_start");
  EXPECT_EQ(plan.steps[3].event.event_type, "heat_cf");
  EXPECT_EQ(plan.steps[4].event.event_type, "fan_resin");
  EXPECT_EQ(plan.steps[4].event.payload, "1");
  EXPECT_EQ(plan.steps[5].event.event_type, "fan_cf");
  EXPECT_EQ(plan.steps[5].event.payload, "1");
}

TEST(StartupPreheatTest, SkipsWhenNoPositiveHeatEventOrEventsOccurAfterFirstTrajectory)
{
  auto seq_gen = make_seq_gen();

  std::deque<StartupEventRecord> non_heat_queue{
    {"fan_resin", "0", 0, 0},
    {"extrude_reset", "2", 1, 1},
  };
  EXPECT_FALSE(build_startup_preheat_plan(non_heat_queue, 2, seq_gen).active);

  std::deque<StartupEventRecord> zero_heat_queue{
    {"heat_resin", "0", 0, 0},
    {"heat_cf", "0", 1, 1},
  };
  EXPECT_FALSE(build_startup_preheat_plan(zero_heat_queue, 2, seq_gen).active);

  std::deque<StartupEventRecord> mid_print_queue{
    {"heat_resin", "250.0", 0, 1317},
    {"fan_resin", "1", 1, 1318},
  };
  EXPECT_FALSE(build_startup_preheat_plan(mid_print_queue, 0, seq_gen).active);
}
