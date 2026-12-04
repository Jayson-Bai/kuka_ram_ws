#include <gtest/gtest.h>

#include <cmath>
#include <locale>
#include <stdexcept>
#include <limits>
#include <string>

#include "uart_bridge/extrusion_wire.hpp"

namespace
{

class CommaUnderscoreNumpunct : public std::numpunct<char>
{
protected:
  char do_decimal_point() const override
  {
    return ',';
  }

  char do_thousands_sep() const override
  {
    return '_';
  }

  std::string do_grouping() const override
  {
    return "\3";
  }
};

TEST(ExtrusionWireMode, ParsesCanonicalV1)
{
  EXPECT_EQ(
    uart_bridge::parse_extrusion_wire_mode("canonical_v1"),
    uart_bridge::ExtrusionWireMode::CanonicalV1);
}

TEST(ExtrusionWireMode, ParsesLegacyV1)
{
  EXPECT_EQ(
    uart_bridge::parse_extrusion_wire_mode("legacy_v1"),
    uart_bridge::ExtrusionWireMode::LegacyV1);
}

TEST(ExtrusionWireMode, RejectsUnknownMode)
{
  EXPECT_THROW(
    uart_bridge::parse_extrusion_wire_mode("unknown"),
    std::invalid_argument);
}

TEST(CanonicalExtrusionWire, FormatsFixedSixCommand)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(42U, 3, 1.2);

  EXPECT_EQ(preparation.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(preparation.candidate.has_value());
  EXPECT_EQ(preparation.candidate->line, "E 42 3 1.200000\n");
}

TEST(CanonicalExtrusionWire, RejectsNonFiniteAndOutOfRangeWithoutStateChange)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto nan = forwarder.prepare(
    1U, 1, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(nan.decision, uart_bridge::ExtrusionDecision::RejectNonFinite);
  EXPECT_FALSE(nan.candidate.has_value());

  const auto positive_infinity = forwarder.prepare(
    2U, 1, std::numeric_limits<double>::infinity());
  EXPECT_EQ(
    positive_infinity.decision,
    uart_bridge::ExtrusionDecision::RejectNonFinite);
  EXPECT_FALSE(positive_infinity.candidate.has_value());

  const auto negative_infinity = forwarder.prepare(
    3U, 1, -std::numeric_limits<double>::infinity());
  EXPECT_EQ(
    negative_infinity.decision,
    uart_bridge::ExtrusionDecision::RejectNonFinite);
  EXPECT_FALSE(negative_infinity.candidate.has_value());

  const auto out_of_range = forwarder.prepare(4U, 1, 1.0e20);
  EXPECT_EQ(
    out_of_range.decision,
    uart_bridge::ExtrusionDecision::RejectOutOfRange);
  EXPECT_FALSE(out_of_range.candidate.has_value());

  const auto zero = forwarder.prepare(5U, 1, 0.0);
  EXPECT_EQ(
    zero.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(zero.candidate.has_value());
}

TEST(CanonicalExtrusionWire, FormatsNegativeValues)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(5U, 2, -0.00000051);

  EXPECT_EQ(preparation.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(preparation.candidate.has_value());
  EXPECT_EQ(preparation.candidate->line, "E 5 2 -0.000001\n");
}

TEST(CanonicalExtrusionWire, SuppressesInitialNegativeQuantizedZero)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(1U, 1, -0.0000004);

  EXPECT_EQ(
    preparation.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(preparation.candidate.has_value());
}

TEST(CanonicalExtrusionWire, ForwardsNegativeQuantizedZeroAsCanonicalZero)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto nonzero = forwarder.prepare(8U, 2, 1.0);
  ASSERT_EQ(nonzero.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(nonzero.candidate.has_value());
  ASSERT_NE(nonzero.candidate->canonical_e_nm, 0);
  forwarder.commit(*nonzero.candidate);

  const auto zero = forwarder.prepare(9U, 2, -0.0000004);

  EXPECT_EQ(zero.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(zero.candidate.has_value());
  EXPECT_EQ(zero.candidate->canonical_e_nm, 0);
  EXPECT_EQ(zero.candidate->line, "E 9 2 0.000000\n");
  EXPECT_EQ(zero.candidate->line.find("-0.000000"), std::string::npos);
}

TEST(CanonicalExtrusionWire, NeverUsesScientificNotation)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(2U, 2, 1234567.25);

  EXPECT_EQ(preparation.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(preparation.candidate.has_value());
  EXPECT_EQ(preparation.candidate->line, "E 2 2 1234567.250000\n");
}

TEST(CanonicalExtrusionWire, IgnoresGlobalNumericLocale)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);
  const std::locale previous_locale = std::locale();
  std::locale::global(std::locale(previous_locale, new CommaUnderscoreNumpunct));

  uart_bridge::ExtrusionPreparation preparation;
  try {
    preparation = forwarder.prepare(1234U, 2, 12.5);
  } catch (...) {
    std::locale::global(previous_locale);
    throw;
  }
  std::locale::global(previous_locale);

  EXPECT_EQ(preparation.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(preparation.candidate.has_value());
  EXPECT_EQ(preparation.candidate->line, "E 1234 2 12.500000\n");
}

TEST(CanonicalExtrusionWire, SuppressesValuesBelowHalfOfSixthDecimal)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(1U, 1, 0.00000049);

  EXPECT_EQ(
    preparation.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(preparation.candidate.has_value());
}

TEST(CanonicalExtrusionWire, RoundsRepresentableValuesAcrossHalfQuantumBoundary)
{
  const double positive_inside = 0.5e-6;
  const long double positive_inside_units =
    static_cast<long double>(positive_inside) * 1'000'000.0L;
  ASSERT_LT(positive_inside_units, 0.5L);

  const uart_bridge::ExtrusionForwarder positive_forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);
  const auto positive_inside_preparation =
    positive_forwarder.prepare(3U, 1, positive_inside);

  EXPECT_EQ(
    positive_inside_preparation.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(positive_inside_preparation.candidate.has_value());

  const double positive_outside = std::nextafter(
    positive_inside, std::numeric_limits<double>::infinity());
  const long double positive_outside_units =
    static_cast<long double>(positive_outside) * 1'000'000.0L;
  ASSERT_GT(positive_outside_units, 0.5L);
  const auto positive_outside_preparation =
    positive_forwarder.prepare(4U, 1, positive_outside);

  EXPECT_EQ(
    positive_outside_preparation.decision,
    uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(positive_outside_preparation.candidate.has_value());
  EXPECT_EQ(positive_outside_preparation.candidate->canonical_e_nm, 1);
  EXPECT_EQ(positive_outside_preparation.candidate->line, "E 4 1 0.000001\n");

  const double negative_inside = -0.5e-6;
  const long double negative_inside_units =
    static_cast<long double>(negative_inside) * 1'000'000.0L;
  ASSERT_GT(negative_inside_units, -0.5L);

  const uart_bridge::ExtrusionForwarder negative_forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);
  const auto negative_inside_preparation =
    negative_forwarder.prepare(5U, 1, negative_inside);

  EXPECT_EQ(
    negative_inside_preparation.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(negative_inside_preparation.candidate.has_value());

  const double negative_outside = std::nextafter(
    negative_inside, -std::numeric_limits<double>::infinity());
  const long double negative_outside_units =
    static_cast<long double>(negative_outside) * 1'000'000.0L;
  ASSERT_LT(negative_outside_units, -0.5L);
  const auto negative_outside_preparation =
    negative_forwarder.prepare(6U, 1, negative_outside);

  EXPECT_EQ(
    negative_outside_preparation.decision,
    uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(negative_outside_preparation.candidate.has_value());
  EXPECT_EQ(negative_outside_preparation.candidate->canonical_e_nm, -1);
  EXPECT_EQ(negative_outside_preparation.candidate->line, "E 6 1 -0.000001\n");
}

TEST(CanonicalExtrusionWire, RoundsValuesAboveHalfOfSixthDecimal)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto preparation = forwarder.prepare(2U, 1, 0.00000051);

  EXPECT_EQ(preparation.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(preparation.candidate.has_value());
  EXPECT_EQ(preparation.candidate->line, "E 2 1 0.000001\n");
}

TEST(CanonicalExtrusionWire, DoesNotSuppressUntilCandidateIsCommitted)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);

  const auto first = forwarder.prepare(10U, 1, 2.0000001);

  EXPECT_EQ(first.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(first.candidate.has_value());

  const auto retry = forwarder.prepare(11U, 1, 2.0000004);

  EXPECT_EQ(retry.decision, uart_bridge::ExtrusionDecision::Send);
  EXPECT_TRUE(retry.candidate.has_value());

  forwarder.commit(*first.candidate);
  const auto duplicate = forwarder.prepare(12U, 1, 2.0000004);

  EXPECT_EQ(
    duplicate.decision,
    uart_bridge::ExtrusionDecision::SuppressDuplicate);
  EXPECT_FALSE(duplicate.candidate.has_value());
}

TEST(CanonicalExtrusionWire, ToolChangeAndReturnToZeroAreForwarded)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);
  const auto first = forwarder.prepare(1U, 1, 3.0);
  ASSERT_EQ(first.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(first.candidate.has_value());
  forwarder.commit(*first.candidate);

  const auto tool_change = forwarder.prepare(2U, 2, 3.0);

  EXPECT_EQ(tool_change.decision, uart_bridge::ExtrusionDecision::Send);
  EXPECT_TRUE(tool_change.candidate.has_value());

  const auto zero = forwarder.prepare(3U, 1, 0.0);

  EXPECT_EQ(zero.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(zero.candidate.has_value());
  EXPECT_EQ(zero.candidate->line, "E 3 1 0.000000\n");
}

TEST(CanonicalExtrusionWire, ResetRestoresInitialZeroSuppression)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::CanonicalV1);
  const auto first = forwarder.prepare(1U, 1, 1.0);
  ASSERT_EQ(first.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(first.candidate.has_value());
  forwarder.commit(*first.candidate);

  forwarder.reset();
  const auto zero = forwarder.prepare(2U, 1, 0.0);

  EXPECT_EQ(
    zero.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(zero.candidate.has_value());
}

}  // namespace

TEST(LegacyExtrusionWire, KeepsOldFloatTextAndDoubleEpsilonDedup)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::LegacyV1);

  const auto first = forwarder.prepare(7U, 2, 1.25);
  EXPECT_EQ(first.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(first.candidate.has_value());
  EXPECT_EQ(first.candidate->line, "E 7 2 1.25\n");
  forwarder.commit(*first.candidate);

  const auto duplicate = forwarder.prepare(8U, 2, 1.25 + 0.5e-9);
  EXPECT_EQ(
    duplicate.decision,
    uart_bridge::ExtrusionDecision::SuppressDuplicate);
  EXPECT_FALSE(duplicate.candidate.has_value());

  const auto changed = forwarder.prepare(9U, 2, 1.25 + 2.0e-9);
  EXPECT_EQ(changed.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(changed.candidate.has_value());

  const auto tool_change = forwarder.prepare(9U, 3, 1.25 + 2.0e-9);
  EXPECT_EQ(tool_change.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(tool_change.candidate.has_value());
}

TEST(LegacyExtrusionWire, SuppressesInitialNearZero)
{
  const uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::LegacyV1);

  const auto near_zero = forwarder.prepare(1U, 1, 0.5e-9);
  EXPECT_EQ(
    near_zero.decision,
    uart_bridge::ExtrusionDecision::SuppressInitialZero);
  EXPECT_FALSE(near_zero.candidate.has_value());

  const auto send = forwarder.prepare(2U, 1, 2.0e-9);
  EXPECT_EQ(send.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(send.candidate.has_value());
}

TEST(LegacyExtrusionWire, ForwardsReturnToZeroAfterCommit)
{
  uart_bridge::ExtrusionForwarder forwarder(
    uart_bridge::ExtrusionWireMode::LegacyV1);

  const auto first = forwarder.prepare(1U, 2, 1.0);
  ASSERT_EQ(first.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(first.candidate.has_value());
  forwarder.commit(*first.candidate);

  const auto zero = forwarder.prepare(2U, 2, 0.0);

  EXPECT_EQ(zero.decision, uart_bridge::ExtrusionDecision::Send);
  ASSERT_TRUE(zero.candidate.has_value());
  EXPECT_EQ(zero.candidate->line, "E 2 2 0\n");
}

TEST(ResinExtrusionScaler, NeverScalesFiberOrNonResinTools)
{
  uart_bridge::ResinExtrusionScaler scaler;

  const auto fiber_1 = scaler.preview(uart_bridge::kFiberToolId, 12.5, 1.8);
  EXPECT_FALSE(fiber_1.is_resin);
  EXPECT_DOUBLE_EQ(fiber_1.scaled_e_abs, 12.5);
  scaler.commit(fiber_1);

  const auto fiber_2 = scaler.preview(uart_bridge::kFiberToolId, 20.0, 0.4);
  EXPECT_FALSE(fiber_2.is_resin);
  EXPECT_DOUBLE_EQ(fiber_2.scaled_e_abs, 20.0);
  scaler.commit(fiber_2);

  const auto tool0 = scaler.preview(0, 5.0, 2.5);
  EXPECT_FALSE(tool0.is_resin);
  EXPECT_DOUBLE_EQ(tool0.scaled_e_abs, 5.0);
}

TEST(ResinExtrusionScaler, ScalesResinIncrementallyWithoutMidPrintStepJump)
{
  uart_bridge::ResinExtrusionScaler scaler;

  const auto s1 = scaler.preview(uart_bridge::kResinToolId, 100.0, 1.0);
  EXPECT_TRUE(s1.is_resin);
  EXPECT_DOUBLE_EQ(s1.scaled_e_abs, 100.0);
  scaler.commit(s1);

  // Operator raises resin scale to 1.2 while resin is at 100.0 mm.
  const auto hold = scaler.preview(uart_bridge::kResinToolId, 100.0, 1.2);
  EXPECT_DOUBLE_EQ(hold.scaled_e_abs, 100.0);
  scaler.commit(hold);

  // Only the +0.5 mm increment is scaled by 1.2 (100.0 + 0.6 = 100.6, no +20.6 jump).
  const auto s2 = scaler.preview(uart_bridge::kResinToolId, 100.5, 1.2);
  EXPECT_NEAR(s2.scaled_e_abs, 100.6, 1e-12);
  scaler.commit(s2);

  // Operator lowers resin scale to 0.5; next +2.0 mm increment adds +1.0 mm.
  const auto s3 = scaler.preview(uart_bridge::kResinToolId, 102.5, 0.5);
  EXPECT_NEAR(s3.scaled_e_abs, 101.6, 1e-12);
  scaler.commit(s3);

  // Retraction (-1.0 mm) also scales incrementally without step jump.
  const auto retract = scaler.preview(uart_bridge::kResinToolId, 101.5, 0.5);
  EXPECT_NEAR(retract.scaled_e_abs, 101.1, 1e-12);
  scaler.commit(retract);
}

TEST(ResinExtrusionScaler, AdjustingScaleDuringFiberDoesNotAffectFiberAndAppliesToNextResin)
{
  uart_bridge::ResinExtrusionScaler scaler;

  // Layer 1 resin ends at 50.0 mm with scale 1.0.
  const auto resin_l1 = scaler.preview(uart_bridge::kResinToolId, 50.0, 1.0);
  EXPECT_DOUBLE_EQ(resin_l1.scaled_e_abs, 50.0);
  scaler.commit(resin_l1);

  // Switch to fiber and change UI scale to 1.3 during fiber printing.
  const auto fiber_a = scaler.preview(uart_bridge::kFiberToolId, 10.0, 1.3);
  EXPECT_DOUBLE_EQ(fiber_a.scaled_e_abs, 10.0);
  scaler.commit(fiber_a);

  const auto fiber_b = scaler.preview(uart_bridge::kFiberToolId, 25.0, 1.3);
  EXPECT_DOUBLE_EQ(fiber_b.scaled_e_abs, 25.0);
  scaler.commit(fiber_b);

  // Case 1: switch back to resin without reset -> no step jump at 50.0, new +2.0 scaled by 1.3.
  const auto resin_l2_hold = scaler.preview(uart_bridge::kResinToolId, 50.0, 1.3);
  EXPECT_DOUBLE_EQ(resin_l2_hold.scaled_e_abs, 50.0);
  scaler.commit(resin_l2_hold);

  const auto resin_l2_move = scaler.preview(uart_bridge::kResinToolId, 52.0, 1.3);
  EXPECT_NEAR(resin_l2_move.scaled_e_abs, 52.6, 1e-12);
  scaler.commit(resin_l2_move);

  // Case 2: after extrude_reset -> starts cleanly from 0.0 with new scale 1.3.
  scaler.reset();
  const auto resin_after_reset = scaler.preview(uart_bridge::kResinToolId, 10.0, 1.3);
  EXPECT_NEAR(resin_after_reset.scaled_e_abs, 13.0, 1e-12);
}

TEST(ResinExtrusionScaler, UncommittedPreviewAndInvalidInputsDoNotMutateState)
{
  uart_bridge::ResinExtrusionScaler scaler;

  const auto first = scaler.preview(uart_bridge::kResinToolId, 10.0, 1.0);
  scaler.commit(first);

  // Preview without commit (e.g. serial write failure) does not advance state.
  const auto failed = scaler.preview(uart_bridge::kResinToolId, 12.0, 1.5);
  EXPECT_NEAR(failed.scaled_e_abs, 13.0, 1e-12);

  // Non-finite raw E or non-positive scale does not corrupt state.
  const auto nan_raw = scaler.preview(
    uart_bridge::kResinToolId, std::numeric_limits<double>::quiet_NaN(), 1.5);
  EXPECT_TRUE(std::isnan(nan_raw.scaled_e_abs));
  scaler.commit(nan_raw);

  const auto bad_scale = scaler.preview(uart_bridge::kResinToolId, 12.0, 0.0);
  EXPECT_TRUE(std::isnan(bad_scale.scaled_e_abs));
  scaler.commit(bad_scale);

  // Subsequent valid step still uses committed baseline (raw=10.0, scaled=10.0).
  const auto retry = scaler.preview(uart_bridge::kResinToolId, 12.0, 2.0);
  EXPECT_NEAR(retry.scaled_e_abs, 14.0, 1e-12);
}
