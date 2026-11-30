from pathlib import Path


UI_PANEL = Path(__file__).resolve().parents[1] / "my_project_ui" / "ui_panel.py"
LAUNCH = (
    Path(__file__).resolve().parents[2]
    / "my_project_startup"
    / "launch"
    / "startup.launch.py"
)


def _ui():
    return UI_PANEL.read_text(encoding="utf-8")


def _launch():
    return LAUNCH.read_text(encoding="utf-8")


def test_runtime_log_checkbox_replaces_manual_diagnostic_export():
    src = _ui()

    assert 'self._runtime_log_check = QtWidgets.QCheckBox(' in src
    assert '"实时写盘运行日志（下次启动生效）"' in src
    assert 'self._runtime_log_check.setChecked(False)' in src
    assert 'self._widget._runtime_log_check.toggled.connect(' in src
    assert 'self._on_runtime_log_toggled' in src
    assert 'col2_layout.addWidget(self._runtime_log_check)' in src

    assert 'QtWidgets.QPushButton("导出诊断日志")' not in src
    assert "_btn_export_uart_log" not in src
    assert "_on_export_diagnostic_log" not in src
    assert "DiagnosticLog" not in src
    assert "_diagnostic_log_history" not in src
    assert "_append_diagnostic" not in src


def test_runtime_log_defaults_off_and_checked_state_is_passed_at_launch():
    src = _ui()
    launch = _launch()

    assert '("runtime_log_enabled", "false"' in src
    toggle = src.split("def _on_runtime_log_toggled", 1)[1].split(
        "\n    def ", 1)[0]
    assert 'self._launch_params["runtime_log_enabled"] = "true" if checked else "false"' in toggle

    launch_argument = launch.split('"runtime_log_enabled",', 1)[1].split(
        "DeclareLaunchArgument", 1)[0]
    assert 'default_value="false"' in launch_argument

    command = src.split("def _do_launch", 1)[1].split("def _on_stop_launch", 1)[0]
    assert "for name, value in self._launch_params.items()" in command
    assert "if value != default" in command
    assert 'cmd.append(f"{name}:={value}")' in command

