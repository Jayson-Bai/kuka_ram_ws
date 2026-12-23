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


def test_rsi_enters_material_change_pause_and_resumes_directly_to_run():
    rsi = _read(RSI)
    assert "PAUSE_MATERIAL_CHANGE" in rsi
    event_block = _between(
        rsi,
        "if (!capture_after_send && should_enter_wait",
        "if (!current_wait_)",
    )
    assert 'current_wait_->event_type == "pause_material_change"' in event_block
    assert "state_.store(State::PAUSE_MATERIAL_CHANGE);" in event_block
    assert 'publish_system_command("MATERIAL_CHANGE_PAUSE");' in event_block

    # Must not pop trajectory on the exact cycle pause_material_change triggers.
    traj_block = _between(
        rsi,
        "if (!current_wait_)",
        "if (capture_after_send",
    )
    assert "state_.load() != State::PAUSE_MATERIAL_CHANGE" in traj_block

    cmd_block = _between(rsi, "void on_system_command", "std::string extract_ipoc")
    resume_block = _between(cmd_block, '} else if (cmd == "RESUME")', '} else if (cmd == "ABORT")')
    assert "cur == State::PAUSE_MATERIAL_CHANGE" in resume_block
    assert "state_.store(State::RUN);" in resume_block


def test_uart_never_forwards_pause_material_change_to_mcu_and_pauses_auto_extrusion():
    uart = _read(UART)
    triggered = _between(
        uart,
        "void on_triggered_event(const PlannedEvent & ev)",
        "bool has_pending_event() const",
    )
    assert 'if (ev.event_type == "pause_material_change")' in triggered
    assert triggered.index('if (ev.event_type == "pause_material_change")') < triggered.index(
        "write_line(oss.str())"
    )
    mc_block = triggered.split('if (ev.event_type == "pause_material_change")', 1)[1].split(
        "return;", 1
    )[0]
    assert "write_line" not in mc_block
    assert "current_event_ = ev" not in mc_block

    sys_cmd = _between(
        uart,
        "void on_system_command(const std::string & cmd)",
        "// ---- runtime logging internals ----",
    )
    assert 'cmd == "MATERIAL_CHANGE_PAUSE"' in sys_cmd
    assert "paused_.store(true);" in sys_cmd


def test_center_system_manager_and_ui_handle_material_change_pause_and_button_safety():
    center = _read(CENTER)
    center_cmd = _between(center, "void on_system_command", "int main")
    assert 'cmd == "MATERIAL_CHANGE_PAUSE"' in center_cmd

    system = _read(SYSTEM_MANAGER)
    assert 'msg->data == "MATERIAL_CHANGE_PAUSE"' in system
    assert 'system_command_ = "MATERIAL_CHANGE_PAUSE";' in system

    ui = _read(UI)
    assert '"MATERIAL_CHANGE_PAUSE"' in ui
    assert "_material_change_banner" in ui
    buttons = _between(ui, "def _update_control_buttons", "def _on_rsi_xml")
    assert 'if state == "PAUSE_REQUESTED":' in buttons
    req_block = buttons.split('if state == "PAUSE_REQUESTED":', 1)[1].split("elif ", 1)[0]
    assert "self._btn_resume.setEnabled(False)" in req_block
    assert '"MATERIAL_CHANGE_PAUSE"' in buttons


def test_manual_pause_safety_fixes_prevent_overextrusion_seq_race_and_z_jump():
    rsi = _read(RSI)
    uart = _read(UART)
    system = _read(SYSTEM_MANAGER)

    # 1. Unique synthetic pause event sequence numbers isolated from normal trajectory seqs.
    assert "kSyntheticPauseEventSeqBase" in rsi
    assert "uint32_t next_pause_event_seq()" in rsi
    assert "kSyntheticPauseEventSeqBase" in uart
    assert "trigger_seq >= kSyntheticPauseEventSeqBase" in uart
    assert "kSyntheticPauseEventSeqBase" in system
    assert "msg->trigger_seq < kSyntheticPauseEventSeqBase" in system

    # 2. Fiber PAUSE_RETURN frame count uses the same default_feed_mm_s_ as descent step.
    begin_return = _between(rsi, "void begin_pause_return()", "void on_system_command")
    assert "default_feed_mm_s_" in begin_return
    assert "frames_for(lift, return_speed)" in begin_return

    # 3. Extrusion offset tracking zeroes E after extrude_reset to avoid re-extruding pause_anchor_.e.
    assert "void apply_pause_extrude_offset(" in rsi
    assert "void clear_pause_extrude_offset()" in rsi
    realign = _between(rsi, "current_state == State::PAUSE_EXTRUDE_REALIGN", "} else if (current_state == State::ABORT)")
    assert "pause_e_offset_" in realign
    assert "to_send.e = 0.0;" in realign
