import re
from pathlib import Path


UART_NODE = Path(__file__).resolve().parents[1] / "src" / "uart_node.cpp"
STARTUP_LAUNCH = (
    Path(__file__).resolve().parents[2]
    / "my_project_startup"
    / "launch"
    / "startup.launch.py"
)


def _source():
    return UART_NODE.read_text(encoding="utf-8")


def _startup_source():
    return STARTUP_LAUNCH.read_text(encoding="utf-8")


def _between(source, start, end):
    assert start in source, f"missing start marker: {start!r}"
    after_start = source.split(start, 1)[1]
    assert end in after_start, f"missing end marker after {start!r}: {end!r}"
    return after_start.split(end, 1)[0]


def test_heartbeat_keeps_guards_and_commits_only_after_write_success():
    heartbeat = _between(
        _source(),
        "void on_heartbeat(const RsiHeartBeat & hb)",
        "void read_loop",
    )

    assert "paused_.load() || aborted_.load() || has_pending_event()" in heartbeat
    assert "resin_scaler_.preview(hb.tool_id, e_for_line, scale)" in heartbeat
    assert "hb.extrude_abs * scale" not in heartbeat
    assert "e_for_line * scale" not in heartbeat
    assert "std::lock_guard<std::mutex> lk(extrude_forward_mutex_)" in heartbeat
    assert "extrusion_forwarder_->prepare" in heartbeat
    assert "write_line(candidate.line)" in heartbeat
    commit_call = "extrusion_forwarder_->commit(candidate);"
    scaler_commit_call = "resin_scaler_.commit(scale_step);"
    assert heartbeat.count(commit_call) == 1
    assert heartbeat.count(scaler_commit_call) == 1
    assert heartbeat.index(
        "std::lock_guard<std::mutex> lk(extrude_forward_mutex_)"
    ) < heartbeat.index(
        "resin_scaler_.preview(hb.tool_id, e_for_line, scale)"
    )
    assert heartbeat.index(
        "resin_scaler_.preview(hb.tool_id, e_for_line, scale)"
    ) < heartbeat.index(
        "extrusion_forwarder_->prepare"
    )
    assert heartbeat.index("extrusion_forwarder_->prepare") < heartbeat.index(
        "write_line(candidate.line)"
    )
    assert heartbeat.index("write_line(candidate.line)") < heartbeat.index(
        commit_call
    )
    assert re.search(
        r"if\s*\(\s*write_line\(candidate\.line\)\s*\)\s*\{\s*"
        r"extrusion_forwarder_->commit\(candidate\);\s*"
        r"resin_scaler_\.commit\(scale_step\);\s*\}",
        heartbeat,
    )
    assert "static_cast<float>(scaled)" not in heartbeat
    assert "should_forward_extrude" not in heartbeat
    assert "send_extrude_command" not in heartbeat


def test_write_line_preserves_log_and_returns_complete_delivery_status():
    write_line = _between(
        _source(),
        "bool write_line(const std::string & line)",
        "void on_print_test_command",
    )

    # TX log now captures the actual write result: the serial write
    # happens first, then the result is captured into the bounded ring.
    # A pre-write "attempt" line would not prove delivery.
    assert "boost::asio::write" in write_line
    assert "capture_line(" in write_line
    assert "Direction::kTx" in write_line
    assert "publish_uart_log(\"TX\", line)" in write_line
    assert write_line.index("boost::asio::write") < write_line.index(
        "capture_line("
    )
    assert write_line.index("capture_line(") < write_line.index(
        "publish_uart_log(\"TX\", line)"
    )
    assert "TX_FAIL" not in write_line
    assert "return ok;" in write_line


def test_node_defaults_to_canonical_and_parses_static_mode():
    source = _source()

    assert re.search(
        r'declare_parameter<std::string>\(\s*"extrusion_wire_mode",'
        r'\s*"canonical_v1"',
        source,
    )
    assert "uart_bridge::parse_extrusion_wire_mode" in source
    assert "std::make_unique<uart_bridge::ExtrusionForwarder>" in source
    callback = _between(source, "add_on_set_parameters_callback(", "//订阅心跳包")
    assert 'p.get_name() == "extrude_scale"' in callback
    assert "extrusion_wire_mode" not in callback


def test_extrusion_wire_mode_is_a_read_only_startup_parameter():
    source = _source()
    mode_setup = _between(
        source,
        'declare_parameter<double>("extrude_scale", 1.0)',
        "param_cb_ = add_on_set_parameters_callback(",
    )

    assert '#include <rcl_interfaces/msg/parameter_descriptor.hpp>' in source
    assert (
        "rcl_interfaces::msg::ParameterDescriptor extrusion_wire_mode_descriptor;"
        in mode_setup
    )
    assert "extrusion_wire_mode_descriptor.read_only = true;" in mode_setup
    assert re.search(
        r'declare_parameter<std::string>\(\s*"extrusion_wire_mode",'
        r'\s*"canonical_v1",\s*extrusion_wire_mode_descriptor\s*\)',
        mode_setup,
    )


def test_startup_launch_passes_extrusion_wire_mode_only_to_uart_node():
    source = _startup_source()
    launch_configuration = (
        'extrusion_wire_mode = LaunchConfiguration("extrusion_wire_mode")'
    )
    uart_parameter = '"extrusion_wire_mode": extrusion_wire_mode,'
    launch_argument_name = '"extrusion_wire_mode",'

    assert source.count(launch_configuration) == 1

    rsi_node = _between(source, "    rsi_node = Node(", "\n    uart_node = Node(")
    uart_node = _between(source, "    uart_node = Node(", "\n    center_node = Node(")
    assert "extrusion_wire_mode" not in rsi_node
    assert uart_node.count(uart_parameter) == 1

    assert '"dispatch_policy": dispatch_policy,' in uart_node
    assert '"uniform_rate_tool1_mm_per_s": ParameterValue(' in uart_node
    assert '"uniform_rate_tool2_mm_per_s": ParameterValue(' in uart_node
    assert "uniform_rate_tool1_mm_per_s, value_type=float" in uart_node
    assert "uniform_rate_tool2_mm_per_s, value_type=float" in uart_node
    for sa_param in (
        "speed_adaptive_rho_tool1",
        "speed_adaptive_rho_tool2",
        "speed_adaptive_filter_mode",
        "speed_adaptive_ema_alpha",
        "speed_adaptive_deadband_mm_s",
        "speed_adaptive_max_v_mm_s",
        "speed_adaptive_max_v_tool2_mm_s",
        "speed_adaptive_dt_max_s",
        "speed_adaptive_stationary_e_mode",
    ):
        assert sa_param not in rsi_node
        assert f'"{sa_param}": ParameterValue(' in uart_node

    extrude_to_abort_arguments = _between(
        source,
        '        DeclareLaunchArgument(\n            "extrude_scale",',
        '        DeclareLaunchArgument(\n            "abort_lift_mm",',
    )
    # extrusion_wire_mode plus policy, two uniform rates, and nine speed_adaptive params
    assert extrude_to_abort_arguments.count("DeclareLaunchArgument(") == 13
    assert re.search(
        r'DeclareLaunchArgument\(\s*"extrusion_wire_mode",\s*'
        r'default_value="canonical_v1",\s*'
        r'description="[^"]*canonical_v1/legacy_v1[^"]*",\s*\)',
        extrude_to_abort_arguments,
    )

    remainder = source
    for expected in (launch_configuration, uart_parameter, launch_argument_name):
        assert remainder.count(expected) == 1
        remainder = remainder.replace(expected, "", 1)
    assert "extrusion_wire_mode" not in remainder


def test_reset_path_delegates_to_pure_forwarder():
    reset = _between(
        _source(),
        "void reset_extrude_forward_state()",
        "void on_heartbeat",
    )

    assert "std::lock_guard<std::mutex> lk(extrude_forward_mutex_)" in reset
    assert "extrusion_forwarder_->reset()" in reset
    assert "resin_scaler_.reset()" in reset


def test_reset_clears_uniform_channels_alongside_forwarder():
    reset = _between(
        _source(),
        "void reset_extrude_forward_state()",
        "void on_heartbeat",
    )

    assert "uniform_.reset()" in reset


def test_dispatch_policy_parameters_are_read_only_startups():
    source = _source()

    assert "dispatch_policy_descriptor.read_only = true" in source
    assert "uniform_rate_descriptor.read_only = true" in source
    assert re.search(
        r'declare_parameter<std::string>\(\s*"dispatch_policy"'
        r'\s*,\s*"seq_bound"',
        source,
    )
    assert re.search(
        r'declare_parameter<double>\(\s*"uniform_rate_tool1_mm_per_s"'
        r'\s*,\s*10\.0',
        source,
    )
    assert re.search(
        r'declare_parameter<double>\(\s*"uniform_rate_tool2_mm_per_s"'
        r'\s*,\s*3\.945',
        source,
    )
    callback = _between(source, "add_on_set_parameters_callback(", "//订阅心跳包")
    assert 'p.get_name() == "dispatch_policy"' not in callback
    assert 'p.get_name() == "uniform_rate_tool1_mm_per_s"' not in callback
    assert 'p.get_name() == "uniform_rate_tool2_mm_per_s"' not in callback


def test_uniform_feedforward_branch_in_on_heartbeat():
    source = _source()
    heartbeat = _between(
        source,
        "void on_heartbeat(const RsiHeartBeat & hb)",
        "void read_loop",
    )

    assert 'dispatch_policy_ == "uniform_feedforward"' in heartbeat
    assert "uniform_.step(in)" in heartbeat
    assert "in.seq_used = hb.seq_used;" in heartbeat
    assert "in.move_type = hb.move_type;" in heartbeat
    assert "in.cmd_stationary = hb.cmd_stationary;" in heartbeat
    assert "if (!out.should_forward)" in heartbeat
    assert "e_for_line = out.e_abs;" in heartbeat
    assert "invalidate_uniform_anchors_if_active();" in heartbeat

    # extrude_reset arms uniform post-reset barrier, and extrude_sync aligns uniform target.
    completion = _between(source, "void check_event_completion()", "bool write_line")
    assert "arm_uniform_post_reset_barrier_if_active(ev.trigger_seq);" in completion
    triggered_sync = _between(
        source,
        'else if (ev.event_type == "extrude_sync")',
        "current_event_ = ev;",
    )
    assert 'if (dispatch_policy_ == "uniform_feedforward")' in triggered_sync
    assert "uniform_.current_e_abs(tool_id)" in triggered_sync

    # seq_bound still passes hb.extrude_abs unchanged through e_for_line
    assert "double e_for_line = hb.extrude_abs" in heartbeat
    assert "resin_scaler_.preview(hb.tool_id, e_for_line, scale)" in heartbeat


def test_extrude_sync_only_scales_resin_tool():
    triggered = _between(
        _source(),
        'else if (ev.event_type == "extrude_sync")',
        "current_event_ = ev;",
    )

    assert "tool_id == uart_bridge::kResinToolId" in triggered
    assert "resin_scaler_.preview" in triggered
    assert "target_mm * extrude_scale_.load()" not in triggered


def test_speed_adaptive_parameters_are_read_only_and_wired_into_heartbeat_and_reset():
    source = _source()
    callback = _between(source, "add_on_set_parameters_callback(", "//订阅心跳包")
    assert "speed_adaptive_descriptor.read_only = true" in source
    assert re.search(
        r'declare_parameter<double>\(\s*"speed_adaptive_max_v_mm_s"'
        r'\s*,\s*17\.0',
        source,
    )
    for name in (
        "speed_adaptive_rho_tool1",
        "speed_adaptive_rho_tool2",
        "speed_adaptive_filter_mode",
        "speed_adaptive_ema_alpha",
        "speed_adaptive_deadband_mm_s",
        "speed_adaptive_max_v_mm_s",
        "speed_adaptive_max_v_tool2_mm_s",
        "speed_adaptive_dt_max_s",
        "speed_adaptive_stationary_e_mode",
    ):
        assert f'"{name}"' in source
        assert f'p.get_name() == "{name}"' not in callback

    assert 'dispatch_policy_ != "speed_adaptive"' in source
    assert "UART dispatch policy: speed_adaptive " in source

    reset = _between(
        source,
        "void reset_extrude_forward_state()",
        "void on_heartbeat",
    )
    assert "speed_adaptive_.reset()" in reset

    heartbeat = _between(
        source,
        "void on_heartbeat(const RsiHeartBeat & hb)",
        "void read_loop",
    )
    assert 'dispatch_policy_ == "speed_adaptive"' in heartbeat
    assert "uart_bridge::parse_ipoc_ms(hb.ipoc)" in heartbeat
    assert "in.cmd_x = hb.cmd_x;" in heartbeat
    assert "in.cmd_y = hb.cmd_y;" in heartbeat
    assert "in.cmd_z = hb.cmd_z;" in heartbeat
    assert "speed_adaptive_.step(in)" in heartbeat
    assert "capture_dispatch" not in source
    assert "invalidate_speed_adaptive_anchors_if_active();" in heartbeat

    sys_cmd = _between(
        source,
        "void on_system_command(const std::string & cmd)",
        "// ---- runtime logging internals ----",
    )
    assert sys_cmd.count("invalidate_speed_adaptive_anchors_if_active();") >= 2

    launch_source = _startup_source()
    logger_node = _between(
        launch_source,
        "    runtime_logger_node = Node(",
        "\n    # 1 Hz UI telemetry aggregator.",
    )
    for meta_key in (
        "dispatch_policy",
        "extrude_scale",
        "speed_adaptive_filter_mode",
        "speed_adaptive_ema_alpha",
        "speed_adaptive_deadband_mm_s",
        "speed_adaptive_max_v_mm_s",
        "speed_adaptive_max_v_tool2_mm_s",
        "speed_adaptive_rho_tool1",
        "speed_adaptive_rho_tool2",
        "uniform_rate_tool1_mm_per_s",
        "uniform_rate_tool2_mm_per_s",
        "npz_name",
        "specimen_tag",
    ):
        assert f'"{meta_key}": ParameterValue(' in logger_node


def test_ipoc_atomic_heartbeat_and_move_type_contract():
    root = Path(__file__).resolve().parents[2]
    hb_msg = (root / "my_project_interfaces" / "msg" / "RsiHeartBeat.msg").read_text(
        encoding="utf-8"
    )
    traj_msg = (root / "my_project_interfaces" / "msg" / "TrajectoryPoint.msg").read_text(
        encoding="utf-8"
    )
    queue_cpp = (root / "control_center" / "src" / "queue_manager.cpp").read_text(
        encoding="utf-8"
    )
    rsi_cpp = (root / "rsi_server" / "src" / "rsi_node.cpp").read_text(
        encoding="utf-8"
    )

    assert "uint8 move_type" in traj_msg
    assert "tp.move_type = row.move_type;" in queue_cpp
    for field in (
        "bool pos_valid",
        "float64 pos_x",
        "float64 pos_y",
        "float64 pos_z",
        "float64 cmd_x",
        "float64 cmd_y",
        "float64 cmd_z",
        "uint8 move_type",
        "bool cmd_stationary",
    ):
        assert field in hb_msg
    assert "void populate_heartbeat(" in rsi_cpp
    assert "hb.pos_valid = pos_valid;" in rsi_cpp
    assert "hb.cmd_x = to_send.x;" in rsi_cpp
    assert "hb.cmd_y = to_send.y;" in rsi_cpp
    assert "hb.cmd_z = to_send.z;" in rsi_cpp
    assert "hb.move_type = to_send.move_type;" in rsi_cpp
    assert "hb.cmd_stationary = cmd_stationary;" in rsi_cpp
