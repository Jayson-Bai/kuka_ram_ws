#ifndef UART_BRIDGE__UNIFORM_FEEDFORWARD_HPP_
#define UART_BRIDGE__UNIFORM_FEEDFORWARD_HPP_

#include <array>
#include <cstdint>
#include <optional>

#include "uart_bridge/extrusion_wire.hpp"

namespace uart_bridge
{

constexpr double kDefaultUniformDtMaxS = 0.05;

struct UniformMoveType
{
  static constexpr uint8_t kTravel = 0;
  static constexpr uint8_t kPrint = 1;
  static constexpr uint8_t kTravelFit = 2;
  static constexpr uint8_t kPrintFit = 3;
  static constexpr uint8_t kEvent = 4;
};

struct UniformFeedforwardConfig
{
  double rate_tool1_mm_per_s{10.0};
  double rate_tool2_mm_per_s{3.945};
  double dt_max_s{kDefaultUniformDtMaxS};
};

struct UniformChannel
{
  bool initialised{false};
  bool has_prev_stamp{false};
  double e_abs{0.0};
  double last_plan_e{0.0};
  int64_t last_stamp_ns{0};
};

struct UniformFeedforwardInput
{
  uint32_t seq_used{0};
  int32_t tool_id{0};
  int64_t stamp_ns{0};
  double extrude_abs_plan{0.0};
  uint8_t move_type{0};
  bool cmd_stationary{false};
};

struct UniformFeedforwardOutput
{
  bool should_forward{false};
  double e_abs{0.0};
  double dt_s{0.0};
};

void validate_uniform_feedforward_config(const UniformFeedforwardConfig & cfg);

class UniformFeedforwardController
{
public:
  explicit UniformFeedforwardController(
    const UniformFeedforwardConfig & cfg = UniformFeedforwardConfig{}) noexcept;

  UniformFeedforwardOutput step(const UniformFeedforwardInput & in) noexcept;

  // Called during pause / abort / blocking event so the first cycle after
  // recovery refreshes its timestamp anchor without integrating across the wait.
  void invalidate_time_anchors() noexcept;

  // Called after extrude_reset completes so any residual pre-reset RSI
  // heartbeat (seq_used <= trigger_seq) is dropped instead of re-anchoring to
  // the stale pre-reset extrusion value.
  void arm_post_reset_barrier(uint32_t trigger_seq) noexcept;

  // Called on extrude_reset / test RESET to clear all per-tool channels and any
  // previously armed post-reset barrier.
  void reset() noexcept;

  // Returns the currently tracked absolute extrusion target for tool_id if that
  // channel has been initialised, for extrude_sync alignment.
  std::optional<double> current_e_abs(int32_t tool_id) const noexcept;

  const UniformFeedforwardConfig & config() const noexcept;

private:
  UniformFeedforwardConfig cfg_{};
  std::array<UniformChannel, 3> channels_{};
  bool post_reset_barrier_active_{false};
  uint32_t post_reset_barrier_seq_{0};
};

}  // namespace uart_bridge

#endif  // UART_BRIDGE__UNIFORM_FEEDFORWARD_HPP_
