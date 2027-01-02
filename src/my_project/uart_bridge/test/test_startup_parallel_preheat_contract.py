from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
RSI = ROOT / "rsi_server" / "src" / "rsi_node.cpp"
RSI_PREHEAT = ROOT / "rsi_server" / "include" / "rsi_server" / "startup_preheat.hpp"
UART = ROOT / "uart_bridge" / "src" / "uart_node.cpp"
UART_TRACKER = ROOT / "uart_bridge" / "include" / "uart_bridge" / "heat_wait_tracker.hpp"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def _between(text: str, start: str, end: str) -> str:
    return text.split(start, 1)[1].split(end, 1)[0]


def test_rsi_orchestrates_startup_fans_off_parallel_heat_and_fans_on_after_threshold():
    rsi = _read(RSI)
    preheat = _read(RSI_PREHEAT)

    assert '#include "rsi_server/startup_preheat.hpp"' in rsi
    assert "advance_startup_preheat(startup_hold_traj)" in rsi
    assert "build_startup_preheat_plan(" in rsi

    # 先关闭两个喷头风扇 -> 再下发加热 -> 再开风扇
    plan_body = preheat.split("inline StartupPreheatPlan build_startup_preheat_plan(", 1)[1]
    close_resin_idx = plan_body.index('StartupEventRecord{"fan_resin", "0"')
    close_cf_idx = plan_body.index('StartupEventRecord{"fan_cf", "0"')
    heat_start_idx = plan_body.index("to_parallel_heat_start_event_type(")
    open_resin_idx = plan_body.index('StartupEventRecord{"fan_resin", "1"')
    open_cf_idx = plan_body.index('StartupEventRecord{"fan_cf", "1"')
    assert close_resin_idx < close_cf_idx < heat_start_idx < open_resin_idx < open_cf_idx

    # 测试模式 RESET 和 ABORT 都必须清空启动预热队列
    reset_block = _between(rsi, "void on_print_test_command", "void publish_system_command")
    assert "startup_preheat_queue_.clear();" in reset_block
    abort_block = _between(rsi, '} else if (cmd == "ABORT")', "std::string extract_ipoc")
    assert "startup_preheat_queue_.clear();" in abort_block


def test_uart_maps_parallel_heat_start_to_standard_ev_and_waits_for_both_heads_at_20c():
    uart = _read(UART)
    tracker = _read(UART_TRACKER)

    assert '#include "uart_bridge/heat_wait_tracker.hpp"' in uart
    assert "is_parallel_heat_start_event(" in uart
    assert "normalize_heat_wire_event_type(" in uart
    assert 'if (event_type == "heat_cf_start")' in uart
    assert 'if (event_type == "heat_resin_start")' in uart

    triggered = _between(
        uart,
        "void on_triggered_event(const PlannedEvent & ev)",
        "bool has_pending_event() const",
    )
    # 发往单片机的串口指令必须使用标准 wire_event_type (heat_cf / heat_resin)
    assert 'oss << "EV " << wire_request_id << " " << wire_event_type << " " << arg << "\\n";' in triggered
    assert "heat_tracker_.register_parallel_start(wire_event_type, parsed_heat_target);" in triggered
    assert "heat_tracker_.register_heat_wait(wire_event_type, parsed_heat_target);" in triggered

    # 挤出屏蔽必须覆盖并行加热过程
    pending = _between(uart, "bool has_pending_event() const", "void reset_extrude_forward_state")
    assert "heat_tracker_.has_active()" in pending

    # 完成条件仍以 20°C 对称阈值为准，并通过 HeatWaitTracker 联检双喷头
    completion = _between(uart, "void check_event_completion()", "bool write_line")
    assert "constexpr float TEMP_EPS = 20.0f;" in completion
    assert "std::abs(snapshot.current_temp_cf - snapshot.target_temp_cf) <= TEMP_EPS" in completion
    assert "std::abs(snapshot.current_temp_resin - snapshot.target_temp_resin) <= TEMP_EPS" in completion
    assert "heat_tracker_.is_ready(" in completion
    assert "heat_tracker_.reset();" in completion

    # ABORT 和测试 RESET 必须清空并行加热追踪器
    reset_block = _between(uart, "void on_print_test_command", "void on_system_command")
    assert "heat_tracker_.reset();" in reset_block
    abort_block = _between(uart, '} else if (cmd == "ABORT")', "// ---- runtime logging internals ----")
    assert "heat_tracker_.reset();" in abort_block
    assert "awaiting_parallel_barrier_" in tracker
