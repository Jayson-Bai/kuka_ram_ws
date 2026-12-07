#ifndef UART_BRIDGE__SPEED_ADAPTIVE_HPP_
#define UART_BRIDGE__SPEED_ADAPTIVE_HPP_

#include <array>
#include <cstdint>
#include <string>

#include "uart_bridge/extrusion_wire.hpp"

namespace uart_bridge
{

constexpr uint8_t kMoveTypeTravel = 0;
constexpr uint8_t kMoveTypePrint = 1;
constexpr uint8_t kMoveTypeTravelFit = 2;
constexpr uint8_t kMoveTypePrintFit = 3;
constexpr uint8_t kMoveTypeEvent = 4;

enum class SpeedAdaptiveFilterMode
{
  VecEma,
  RawNorm
};

enum class SpeedAdaptiveStationaryMode
{
  Passthrough,
  Ignore
};

struct SpeedAdaptiveConfig
{
  double rho_tool1{1.0};
  double rho_tool2{0.395};
  SpeedAdaptiveFilterMode filter_mode{SpeedAdaptiveFilterMode::VecEma};
  double ema_alpha{0.25};
  double deadband_mm_s{0.8};
  double max_v_mm_s{17.0};
  // Optional independent velocity clamp for resin (tool2); 0.0 inherits max_v_mm_s.
  double max_v_tool2_mm_s{0.0};
  double dt_max_s{0.05};
  SpeedAdaptiveStationaryMode stationary_e_mode{SpeedAdaptiveStationaryMode::Passthrough};
};

struct SpeedAdaptiveChannel
{
  bool initialised{false};
  bool has_prev_pos{false};
  bool has_prev_cmd{false};
  bool has_prev_stamp{false};
  double e_abs{0.0};
  double last_plan_e{0.0};
  double last_cmd_x{0.0};
  double last_cmd_y{0.0};
  double last_cmd_z{0.0};
  double last_pos_x{0.0};
  double last_pos_y{0.0};
  double last_pos_z{0.0};
  double vx_filt{0.0};
  double vy_filt{0.0};
  double vz_filt{0.0};
  int64_t last_ipoc{-1};
  int64_t last_stamp_ns{0};
};

struct SpeedAdaptiveInput
{
  int32_t tool_id{0};
  int64_t ipoc{-1};
  int64_t stamp_ns{0};
  double extrude_abs_plan{0.0};
  bool pos_valid{false};
  double pos_x{0.0};
  double pos_y{0.0};
  double pos_z{0.0};
  double cmd_x{0.0};
  double cmd_y{0.0};
  double cmd_z{0.0};
  uint8_t move_type{0};
};

struct SpeedAdaptiveOutput
{
  bool valid_tool{false};
  double e_abs{0.0};
  double v_tcp_raw_mm_s{0.0};
  double v_tcp_filt_mm_s{0.0};
  double v_tcp_eff_mm_s{0.0};
  double dt_s{0.0};
};

int64_t parse_ipoc_ms(const std::string & ipoc) noexcept;
SpeedAdaptiveFilterMode parse_speed_adaptive_filter_mode(const std::string & value);
SpeedAdaptiveStationaryMode parse_speed_adaptive_stationary_mode(const std::string & value);
const char * speed_adaptive_filter_mode_name(SpeedAdaptiveFilterMode mode) noexcept;
const char * speed_adaptive_stationary_mode_name(SpeedAdaptiveStationaryMode mode) noexcept;
void validate_speed_adaptive_config(const SpeedAdaptiveConfig & cfg);

class SpeedAdaptiveController
{
public:
  explicit SpeedAdaptiveController(
    const SpeedAdaptiveConfig & cfg = SpeedAdaptiveConfig{}) noexcept;

  SpeedAdaptiveOutput step(const SpeedAdaptiveInput & in) noexcept;

  // Called during pause / abort / blocking event so the first cycle after
  // recovery re-anchors TCP pose & timestamp without integrating across the wait.
  void invalidate_motion_anchors() noexcept;

  // Called on extrude_reset / test RESET to clear all per-tool channels.
  void reset() noexcept;

  const SpeedAdaptiveConfig & config() const noexcept;

private:
  SpeedAdaptiveConfig cfg_{};
  std::array<SpeedAdaptiveChannel, 3> channels_{};
};

}  // namespace uart_bridge

#endif  // UART_BRIDGE__SPEED_ADAPTIVE_HPP_
