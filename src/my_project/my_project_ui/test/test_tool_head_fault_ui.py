import os

import pytest


def test_tool_head_fault_pause_displays_alarm_and_recovers_on_resume():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

    rclpy = pytest.importorskip("rclpy")
    from my_project_interfaces.msg import PlannedEvent, PrintHeadStatus, UiStatus
    from python_qt_binding import QtCore, QtWidgets
    from my_project_ui.ui_panel import MyProjectUiPlugin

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

    node = rclpy.create_node("test_tool_head_fault_ui_node")
    context = _DummyContext(node)
    plugin = MyProjectUiPlugin(context)
    widget = plugin._widget
    emitted_commands = []
    widget.command_submit.connect(emitted_commands.append)

    try:
        # 1. Fault state with both heads idle (current_tool == 0)
        msg = UiStatus()
        msg.state = "TOOL_HEAD_FAULT_PAUSE"
        msg.printhead_status_valid = True
        msg.printhead_status = PrintHeadStatus()
        msg.printhead_status.current_tool = 0
        msg.current_event_valid = True
        msg.current_event = PlannedEvent()
        msg.current_event.event_type = "tool_change_resin"
        msg.current_event.payload = "2"
        msg.current_event.trigger_seq = 42

        widget._update_ui(msg)
        app.processEvents()

        assert widget._labels["System State"].text() == "喷头异常"
        assert not widget._tool_head_fault_banner.isHidden()
        assert "喷头异常" in widget._tool_head_fault_banner.text()
        assert "树脂" in widget._tool_head_fault_banner.text()
        assert widget._current_tool_value.text() == "喷头异常"
        assert widget._labels["Carbon Fiber State"].text() == "空闲（异常）"
        assert widget._labels["Resin State"].text() == "空闲（异常）"
        assert not widget._btn_pause.isEnabled()
        assert widget._btn_resume.isEnabled()
        assert widget._btn_stop.isEnabled()

        # 2. Operator repairs a printhead (current_tool becomes 1) while still paused
        msg_repaired = UiStatus()
        msg_repaired.state = "TOOL_HEAD_FAULT_PAUSE"
        msg_repaired.printhead_status_valid = True
        msg_repaired.printhead_status = PrintHeadStatus()
        msg_repaired.printhead_status.current_tool = 1
        msg_repaired.current_event_valid = True
        msg_repaired.current_event = msg.current_event

        widget._update_ui(msg_repaired)
        app.processEvents()

        assert widget._labels["System State"].text() == "喷头异常"
        assert not widget._tool_head_fault_banner.isHidden()
        assert widget._current_tool_value.text() == "碳纤维"
        assert widget._labels["Carbon Fiber State"].text() == "使用中"
        assert widget._labels["Resin State"].text() == "空闲"
        assert widget._btn_resume.isEnabled()

        # 3. Operator clicks Resume
        widget._btn_resume.click()
        app.processEvents()
        assert emitted_commands == ["RESUME"]

        # 4. System resumes RUNNING after tool change succeeds
        msg_running = UiStatus()
        msg_running.state = "RUNNING"
        msg_running.printhead_status_valid = True
        msg_running.printhead_status = PrintHeadStatus()
        msg_running.printhead_status.current_tool = 2

        widget._update_ui(msg_running)
        app.processEvents()

        assert widget._labels["System State"].text() == "RUNNING"
        assert widget._tool_head_fault_banner.isHidden()
        assert widget._current_tool_value.text() == "树脂"
        assert widget._labels["Carbon Fiber State"].text() == "空闲"
        assert widget._labels["Resin State"].text() == "使用中"
        assert widget._btn_pause.isEnabled()
        assert not widget._btn_resume.isEnabled()
        assert widget._btn_stop.isEnabled()
    finally:
        plugin.shutdown_plugin()
        node.destroy_node()
        if did_init and rclpy.ok():
            rclpy.shutdown()
