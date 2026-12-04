import os
import time
from pathlib import Path

import pytest


UI_PANEL = (
    Path(__file__).resolve().parents[1]
    / "my_project_ui"
    / "ui_panel.py"
)


def test_live_extrude_scale_ui_indicates_resin_only_incremental_effect():
    src = UI_PANEL.read_text(encoding="utf-8")
    assert 'QtWidgets.QLabel("树脂挤出倍率")' in src
    assert "仅对树脂（tool2）后续挤出增量生效，不影响碳纤维（tool1）" in src
    assert 'Parameter("extrude_scale", Parameter.Type.DOUBLE, value)' in src
    assert '已应用（仅树脂增量生效）。' in src


def test_rqt_plugin_startup_and_extrude_scale_callbacks():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    rclpy = pytest.importorskip("rclpy")
    from rcl_interfaces.msg import SetParametersResult
    from python_qt_binding import QtCore, QtWidgets
    from my_project_ui.ui_panel import MyProjectUiPlugin

    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication([])

    did_init = False
    if not rclpy.ok():
        rclpy.init(args=None)
        did_init = True

    received_params = []
    reject_next = {"enabled": False, "reason": "simulated rejection"}

    class _DummyContext(QtCore.QObject):
        def __init__(self, node):
            super().__init__()
            self.node = node
            self.widgets = []

        def serial_number(self):
            return 1

        def add_widget(self, widget):
            self.widgets.append(widget)

    ui_node = rclpy.create_node("test_rqt_ui_extrude_scale_plugin")
    uart_mock_node = rclpy.create_node("uart_node")
    uart_mock_node.declare_parameter("extrude_scale", 1.0)

    def _on_set_parameters(params):
        for param in params:
            received_params.append((param.name, param.value))
            if reject_next["enabled"]:
                return SetParametersResult(
                    successful=False, reason=reject_next["reason"]
                )
            if param.name == "extrude_scale" and param.value <= 0.0:
                return SetParametersResult(
                    successful=False,
                    reason="extrude_scale must be finite and > 0",
                )
        return SetParametersResult(successful=True)

    uart_mock_node.add_on_set_parameters_callback(_on_set_parameters)

    plugin = None
    try:
        context = _DummyContext(ui_node)
        plugin = MyProjectUiPlugin(context)
        assert len(context.widgets) == 1
        widget = plugin._widget

        # Wait for the parameter service client to discover /uart_node/set_parameters
        deadline = time.monotonic() + 5.0
        while not plugin._param_client.service_is_ready():
            assert time.monotonic() < deadline, "mock /uart_node/set_parameters not ready"
            rclpy.spin_once(uart_mock_node, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()

        # Verify initial UI state
        assert widget.current_extrude_scale() == pytest.approx(1.0)
        assert widget._extrude_scale_value.text() == "1.000"
        assert "仅对树脂（tool2）后续挤出增量生效" in widget._extrude_scale_value.toolTip()

        # Invalid inputs should not call the ROS service or alter the current scale
        widget._extrude_scale_input.setText("")
        widget._extrude_scale_apply.click()
        assert widget._extrude_scale_status.text() == "请输入倍率值。"
        assert received_params == []

        widget._extrude_scale_input.setText("0")
        widget._extrude_scale_apply.click()
        assert widget._extrude_scale_status.text() == "倍率必须大于 0。"
        assert received_params == []

        # Valid click submission: 1.25
        widget._extrude_scale_input.setText("1.25")
        widget._extrude_scale_apply.click()
        deadline = time.monotonic() + 5.0
        while widget._extrude_scale_value.text() != "1.250":
            assert time.monotonic() < deadline, (
                f"timed out waiting for 1.250, status={widget._extrude_scale_status.text()!r}"
            )
            rclpy.spin_once(uart_mock_node, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()

        assert received_params[-1] == ("extrude_scale", pytest.approx(1.25))
        assert widget.current_extrude_scale() == pytest.approx(1.25)
        assert widget._extrude_scale_status.text() == "已应用（仅树脂增量生效）。"

        # Valid returnPressed submission: 0.85
        widget._extrude_scale_input.setText("0.85")
        widget._extrude_scale_input.returnPressed.emit()
        deadline = time.monotonic() + 5.0
        while widget._extrude_scale_value.text() != "0.850":
            assert time.monotonic() < deadline, (
                f"timed out waiting for 0.850, status={widget._extrude_scale_status.text()!r}"
            )
            rclpy.spin_once(uart_mock_node, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()

        assert received_params[-1] == ("extrude_scale", pytest.approx(0.85))
        assert widget.current_extrude_scale() == pytest.approx(0.85)
        assert widget._extrude_scale_status.text() == "已应用（仅树脂增量生效）。"

        # Rejected parameter response must NOT overwrite displayed current scale
        reject_next["enabled"] = True
        widget._extrude_scale_input.setText("2.5")
        widget._extrude_scale_apply.click()
        deadline = time.monotonic() + 5.0
        while widget._extrude_scale_status.text() != "simulated rejection":
            assert time.monotonic() < deadline, (
                f"timed out waiting for rejection, status={widget._extrude_scale_status.text()!r}"
            )
            rclpy.spin_once(uart_mock_node, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()

        assert widget.current_extrude_scale() == pytest.approx(0.85)
        assert widget._extrude_scale_value.text() == "0.850"

        # Pause/resume float launch params must stay float-formatted (never integer strings like "15")
        plugin._sync_pause_process_parameters()
        for key in (
            "resin_retract_length_mm",
            "resin_retract_speed_mm_s",
            "resin_prime_length_mm",
            "resin_prime_speed_mm_s",
            "prime_settle_s",
            "cut_lift_mm",
            "cut_retract_delay_s",
            "cut_travel_delay_s",
            "default_feed_mm_s",
        ):
            val = plugin._launch_params[key]
            assert "." in val or "e" in val.lower(), f"{key} formatted as int: {val!r}"
    finally:
        if plugin is not None:
            plugin.shutdown_plugin()
        uart_mock_node.destroy_node()
        ui_node.destroy_node()
        if did_init and rclpy.ok():
            rclpy.shutdown()
