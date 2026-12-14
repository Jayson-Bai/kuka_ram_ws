from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RSI = ROOT / "rsi_server" / "src" / "rsi_node.cpp"
CENTER = ROOT / "control_center" / "src" / "center_node.cpp"
UART = ROOT / "uart_bridge" / "src" / "uart_node.cpp"
UI = ROOT / "my_project_ui" / "my_project_ui" / "ui_panel.py"


def _read(path):
    return path.read_text(encoding="utf-8")


def _between(text, start, end):
    return text.split(start, 1)[1].split(end, 1)[0]


def test_pause_stops_on_the_actually_sent_frame_without_draining_queue():
    rsi = _read(RSI)
    command = _between(rsi, "void on_system_command", "std::string extract_ipoc")
    request = _between(command, 'cmd == "REQUEST_PAUSE"', '} else if (cmd == "PAUSE")')
    assert "pause_request_active_.store(true)" in request
    assert "pause_anchor_ =" not in request

    cycle = _between(
        rsi, "if (current_state == State::RUN || current_state == State::PAUSE_ARMED)",
        "} else if (current_state == State::WAIT)")
    assert "pause_anchor_pending_.load()" in cycle
    assert "capture_pause_anchor(to_send)" in cycle
    assert cycle.index("pop_next_traj") < cycle.index("capture_pause_anchor")
    assert "pause_anchor_pending_.load()" in cycle


def test_center_stops_new_points_immediately_but_keeps_existing_queue():
    center = _read(CENTER)
    command = _between(center, "void on_system_command", "int main")
    request = _between(command, 'cmd == "REQUEST_PAUSE"', '} else if (cmd == "PAUSE_READY")')
    assert "paused_.store(true)" in request
    assert "queue_manager_->clear()" not in request
    complete = _between(center, "void check_print_complete", "void publish_system_command")
    assert "paused_.load()" in complete


def test_resin_lifts_and_retracts_concurrently_then_primes_before_resume():
    rsi = _read(RSI)
    assert "PAUSE_RESIN_LIFT_RETRACT" in rsi
    assert "PAUSE_RESIN_PRIME" in rsi
    assert "PAUSE_EXTRUDE_REALIGN" in rsi
    motion = _between(
        rsi, "current_state == State::PAUSE_RESIN_LIFT_RETRACT",
        "current_state == State::PAUSE_FIBER_CUT")
    setup = _between(rsi, "void begin_resin_pause_motion", "void begin_resin_prime")
    assert "to_send.z = std::min" in motion
    assert "to_send.e = std::max" in motion
    assert "resin_retract_length_mm_" in setup
    assert "pause_retract_mm_" not in motion
    prime = _between(
        rsi, "current_state == State::PAUSE_RESIN_PRIME",
        "current_state == State::PAUSE_EXTRUDE_REALIGN")
    assert "to_send.z" not in prime
    prime_setup = _between(rsi, "void begin_resin_prime", "void begin_fiber_pause_cut")
    assert "resin_prime_length_mm_" in prime_setup
    assert "prime_settle_s_" in prime_setup


def test_fiber_pause_reuses_cut_sequence_and_resume_descends_without_refill():
    rsi = _read(RSI)
    assert "PAUSE_FIBER_CUT" in rsi
    sequence = _between(
        rsi, "void begin_fiber_pause_cut", "void begin_pause_return")
    for token in (
        "extrude_reset", "cut", "extrude_sync", "cut_lift_mm_",
        "cut_retract_delay_s_", "cut_travel_delay_s_",
    ):
        assert token in sequence
    descent = _between(
        rsi, "current_state == State::PAUSE_RETURN",
        "current_state == State::PAUSE_RESIN_PRIME")
    assert "to_send.z -=" in descent
    assert "to_send.e +=" not in descent
    realign = _between(
        rsi, "current_state == State::PAUSE_EXTRUDE_REALIGN",
        "} else if (current_state == State::ABORT)")
    assert "to_send = pause_anchor_" in realign
    assert "begin_extrude_realign" in rsi


def test_uart_pause_flag_does_not_block_pause_motion_extrusion():
    uart = _read(UART)
    command = _between(uart, "void on_system_command", "void capture_line")
    assert 'cmd == "REQUEST_PAUSE"' not in command
    assert 'cmd == "PAUSE"' in command


def test_pause_resume_motion_and_extrusion_have_no_frame_jumps():
    rsi = _read(RSI)
    resin = _between(
        rsi, "current_state == State::PAUSE_RESIN_LIFT_RETRACT",
        "current_state == State::PAUSE_FIBER_CUT")
    assert "std::min(to_send.z + pause_lift_step_mm_, target_z)" in resin
    assert "std::max(to_send.e - pause_retract_step_mm_, target_e)" in resin

    fiber = _between(rsi, "TrajectoryPoint advance_fiber_pause_cut", "void begin_extrude_realign")
    assert "std::min(tp.z + lift_step, target_z)" in fiber
    assert "std::min(tp.e + lift_step, target_e)" in fiber
    assert "cut_lift_mm_ * cut_retract_ratio_" in fiber
    assert "std::max(tp.e - lift_step, retract_target_e)" in fiber

    returning = _between(rsi, "current_state == State::PAUSE_RETURN", "current_state == State::PAUSE_RESIN_PRIME")
    assert "default_feed_mm_s_" in returning
    assert "to_send.z < pause_anchor_.z" in returning

    realign = _between(rsi, "current_state == State::PAUSE_EXTRUDE_REALIGN", "current_state == State::ABORT")
    assert realign.index("is_wait_cleared") < realign.index("to_send = pause_anchor_")
    assert "to_send.z = last_sent_->z" not in realign

    center = _read(CENTER)
    publish = _between(center, "void publish_from_queue", "publish_events")
    assert "while (resume_publish_baseline_pending_.load()" in publish
