from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
RSI = ROOT / "rsi_server" / "src" / "rsi_node.cpp"
CENTER = ROOT / "control_center" / "src" / "center_node.cpp"
SYSTEM_MANAGER = ROOT / "control_center" / "src" / "system_manager_node.cpp"
UART = ROOT / "uart_bridge" / "src" / "uart_node.cpp"
UI = ROOT / "my_project_ui" / "my_project_ui" / "ui_panel.py"


def _read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def _between(text: str, start: str, end: str) -> str:
    return text.split(start, 1)[1].split(end, 1)[0]


def test_uart_checks_both_tools_idle_before_sending_tool_change():
    uart = _read(UART)
    assert "bool is_tool_change_event(const std::string & event_type)" in uart
    assert "bool are_both_tools_idle(int32_t current_tool)" in uart
    assert "return current_tool != 1 && current_tool != 2;" in uart

    triggered = _between(
        uart,
        "void on_triggered_event(const PlannedEvent & ev)",
        "bool has_pending_event() const",
    )
    assert "if (is_tool_change_event(ev.event_type))" in triggered
    assert "are_both_tools_idle(current_tool)" in triggered
    assert "block_tool_change_for_idle_fault(ev, current_tool);" in triggered
    assert triggered.index("if (is_tool_change_event(ev.event_type))") < triggered.index(
        "write_line(oss.str())"
    )

    guard_block = triggered.split("if (is_tool_change_event(ev.event_type))", 1)[1].split(
        "return;", 1
    )[0]
    assert "write_line" not in guard_block
    assert "current_event_ = ev" not in guard_block

    blocker = _between(
        uart,
        "void block_tool_change_for_idle_fault(",
        "void on_triggered_event(",
    )
    assert "current_event_.reset();" in blocker
    assert "tool_head_fault_active_.store(true);" in blocker
    assert "paused_.store(true);" in blocker
    assert 'publish_system_command("TOOL_HEAD_FAULT_PAUSE");' in blocker
    assert "write_line" not in blocker

    heartbeat = _between(
        uart,
        "void on_heartbeat(const RsiHeartBeat & hb)",
        "void read_loop",
    )
    assert "tool_head_fault_active_.load()" in heartbeat

    sys_cmd = _between(
        uart,
        "void on_system_command(const std::string & cmd)",
        "// ---- runtime logging internals ----",
    )
    assert 'cmd == "TOOL_HEAD_FAULT_PAUSE"' in sys_cmd
    assert "tool_head_fault_active_.store(true);" in sys_cmd


def test_rsi_holds_position_on_tool_head_fault_and_redispatches_on_resume():
    rsi = _read(RSI)
    assert "PAUSE_TOOL_HEAD_FAULT" in rsi
    assert "tool_head_fault_resume_pending_" in rsi

    hold_block = _between(
        rsi,
        "current_state == State::PAUSE_TOOL_HEAD_FAULT",
        "} else if (current_state == State::PAUSE_RETURN)",
    )
    assert "tool_head_fault_resume_pending_.exchange(false)" in hold_block
    assert "triggered_event_pub_->publish(*current_wait_);" in hold_block
    assert "state_.store(State::WAIT);" in hold_block
    assert "pop_next_traj" not in hold_block

    cmd_block = _between(rsi, "void on_system_command", "std::string extract_ipoc")
    fault_cmd = _between(
        cmd_block,
        '} else if (cmd == "TOOL_HEAD_FAULT_PAUSE")',
        '} else if (cmd == "RESUME")',
    )
    assert "state_.store(State::PAUSE_TOOL_HEAD_FAULT);" in fault_cmd

    resume_cmd = _between(
        cmd_block,
        '} else if (cmd == "RESUME")',
        '} else if (cmd == "ABORT")',
    )
    assert "cur == State::PAUSE_TOOL_HEAD_FAULT" in resume_cmd
    assert "tool_head_fault_resume_pending_.store(true);" in resume_cmd


def test_center_system_manager_and_ui_handle_tool_head_fault_pause():
    center = _read(CENTER)
    center_cmd = _between(center, "void on_system_command", "int main")
    assert 'cmd == "TOOL_HEAD_FAULT_PAUSE"' in center_cmd
    assert "paused_.store(true);" in center_cmd

    system = _read(SYSTEM_MANAGER)
    assert 'msg->data == "TOOL_HEAD_FAULT_PAUSE"' in system
    assert 'system_command_ = "TOOL_HEAD_FAULT_PAUSE";' in system
    assert 'out.state == "TOOL_HEAD_FAULT_PAUSE"' in system
    assert "喷头异常" in system

    ui = _read(UI)
    assert '"TOOL_HEAD_FAULT_PAUSE": "#b42318"' in ui
    assert "_tool_head_fault_banner" in ui
    assert '"喷头异常"' in ui
    buttons = _between(ui, "def _update_control_buttons", "def _on_rsi_xml")
    assert '"TOOL_HEAD_FAULT_PAUSE"' in buttons
