import os
from pathlib import Path

import pytest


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

    launch_section = src.split("# ======== Launch Control 区域 ========", 1)[1].split(
        "# Add all boxes to col2_layout in the desired order", 1
    )[0]
    assert 'self._runtime_log_check = QtWidgets.QCheckBox(' in launch_section
    assert '"实时写盘运行日志（下次启动生效）"' in launch_section
    assert 'self._runtime_log_check.setChecked(False)' in launch_section
    assert 'runtime_log_row.addWidget(self._runtime_log_check)' in launch_section
    assert 'launch_inner.addLayout(runtime_log_row)' in launch_section
    assert 'self._widget._runtime_log_check.toggled.connect(' in src
    assert 'self._on_runtime_log_toggled' in src
    assert 'col2_layout.addWidget(self._runtime_log_check)' not in src
    assert '"运行日志"' in src.split("_LAUNCH_GROUPS_ORDER =", 1)[1].split("\n", 1)[0]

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
    assert "self._widget._runtime_log_check.setEnabled(False)" in command

    stop_launch = src.split("def _on_stop_launch", 1)[1].split(
        "def _check_launch_process", 1
    )[0]
    assert "self._widget._runtime_log_check.setEnabled(True)" in stop_launch

    check_launch = src.split("def _check_launch_process", 1)[1].split(
        "def shutdown_plugin", 1
    )[0]
    assert "self._widget._runtime_log_check.setEnabled(True)" in check_launch

    settings = src.split("def _on_launch_settings", 1)[1].split(
        "def _update_active_dispatch_policy_label", 1
    )[0]
    assert "self._sync_runtime_log_checkbox()" in settings


def test_runtime_log_checkbox_visible_in_launch_box_and_controls_launch_cmd(monkeypatch):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    rclpy = pytest.importorskip("rclpy")
    from python_qt_binding import QtCore, QtWidgets
    from my_project_ui import ui_panel
    from my_project_ui.ui_panel import (
        MyProjectUiPlugin,
        _LaunchSettingsDialog,
        _MODE_PAGE_PRINT,
        _MODE_PAGE_TEST,
    )

    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication([])

    did_init = False
    if not rclpy.ok():
        rclpy.init(args=None)
        did_init = True

    class _DummyContext(QtCore.QObject):
        def __init__(self, node):
            super().__init__()
            self.node = node
            self.widgets = []

        def serial_number(self):
            return 1

        def add_widget(self, widget):
            self.widgets.append(widget)

    class _FakeProc:
        pid = 999999

        def __init__(self):
            self._rc = None

        def poll(self):
            return self._rc

        def terminate(self):
            self._rc = 0

    launched_cmds = []

    def _fake_popen(cmd, **kwargs):
        launched_cmds.append(list(cmd))
        return _FakeProc()

    monkeypatch.setattr(ui_panel.subprocess, "Popen", _fake_popen)
    monkeypatch.setattr(ui_panel.os, "getpgid", lambda pid: pid)
    monkeypatch.setattr(ui_panel.os, "killpg", lambda pgid, sig: None)

    ui_node = rclpy.create_node("test_rqt_runtime_log_toggle_plugin")
    plugin = None
    try:
        context = _DummyContext(ui_node)
        plugin = MyProjectUiPlugin(context)
        widget = plugin._widget
        widget.resize(1600, 960)
        widget.show()
        app.processEvents()

        # Verify visible inside launch_box and above the fold in both modes
        assert widget._runtime_log_check.parent() is widget._launch_box
        assert widget._runtime_log_check.isChecked() is False
        assert plugin._launch_params["runtime_log_enabled"] == "false"

        for mode in (_MODE_PAGE_PRINT, _MODE_PAGE_TEST):
            widget._set_active_mode(mode)
            app.processEvents()
            widget._dynamic_align()
            app.processEvents()
            assert widget._runtime_log_check.isVisible() is True
            pos = widget._runtime_log_check.mapTo(
                widget, widget._runtime_log_check.rect().bottomLeft()
            )
            assert pos.y() <= widget.height(), (
                f"runtime log checkbox clipped below fold in {mode}: bottom y={pos.y()} > {widget.height()}"
            )

        # Case 1: Unchecked -> does not pass runtime_log_enabled:=true
        assert plugin._do_launch("/tmp/sample.npz") is True
        assert all(not arg.startswith("runtime_log_enabled:=") for arg in launched_cmds[-1])
        assert widget._runtime_log_check.isEnabled() is False
        assert "运行日志: 关闭" in widget._launch_status.text()

        plugin._on_stop_launch()
        assert widget._runtime_log_check.isEnabled() is True

        # Case 2: Checked before launch -> passes runtime_log_enabled:=true
        widget._runtime_log_check.setChecked(True)
        app.processEvents()
        assert plugin._launch_params["runtime_log_enabled"] == "true"
        assert plugin._do_launch("/tmp/sample.npz") is True
        assert "runtime_log_enabled:=true" in launched_cmds[-1]
        assert widget._runtime_log_check.isEnabled() is False
        assert "运行日志: 开启" in widget._launch_status.text()

        plugin._on_stop_launch()
        assert widget._runtime_log_check.isEnabled() is True

        # Case 3: Settings dialog exposes runtime_log_enabled as a QCheckBox and syncs back
        dialog = _LaunchSettingsDialog(plugin._launch_params, widget)
        assert "runtime_log_enabled" in dialog._inputs
        assert isinstance(dialog._inputs["runtime_log_enabled"], QtWidgets.QCheckBox)
        assert dialog._inputs["runtime_log_enabled"].isChecked() is True
        dialog._inputs["runtime_log_enabled"].setChecked(False)
        plugin._launch_params.update(dialog.get_params())
        plugin._sync_runtime_log_checkbox()
        assert widget._runtime_log_check.isChecked() is False
        assert plugin._launch_params["runtime_log_enabled"] == "false"
    finally:
        if plugin is not None:
            plugin.shutdown_plugin()
        ui_node.destroy_node()
        if did_init and rclpy.ok():
            rclpy.shutdown()

