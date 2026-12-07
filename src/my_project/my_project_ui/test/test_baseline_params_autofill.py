"""Tests for NPZ-driven baseline rate auto-prefill and extrude_scale relaunch sync."""

import json
import os
from pathlib import Path
import time

import numpy as np
import pytest

from my_project_ui.baseline_params import (
    compute_safe_resin_max_v,
    estimate_baseline_params_from_npz,
)


def _make_segment(start_seq, layer, tool_id, n_pts, v_mm_s, rho, dt=0.004, move_type=3):
    seq = np.arange(start_seq, start_seq + n_pts, dtype=np.uint32)
    step = v_mm_s * dt
    x = np.arange(n_pts, dtype=np.float32) * step
    y = np.zeros(n_pts, dtype=np.float32)
    z = np.full(n_pts, float(layer) * 0.5, dtype=np.float32)
    e = np.arange(n_pts, dtype=np.float32) * (step * rho)
    tid = np.full(n_pts, tool_id, dtype=np.uint8)
    mt = np.full(n_pts, move_type, dtype=np.uint8)
    ef = np.zeros(n_pts, dtype=np.uint8)
    li = np.full(n_pts, layer, dtype=np.uint32)
    return dict(seq=seq, x=x, y=y, z=z, e=e, tool_id=tid, move_type=mt, event_flag=ef, layer_index=li)


def _concat_segments(segs):
    keys = segs[0].keys()
    return {k: np.concatenate([s[k] for s in segs]) for k in keys}


def _save_npz(path: Path, arrays: dict, dt: float = 0.004):
    manifest = json.dumps({"sample_period_s": dt})
    np.savez(path, core_injection_manifest=np.array(manifest), **arrays)


def test_estimate_prefers_interior_resin_layers_over_narrow_first_layer_and_top(tmp_path):
    # Mimic Exp 3: L0 narrow brim/bottom (rho=0.186), L1..L2 body (rho=0.394, v=20), L3 top (rho=0.424)
    segs = [
        _make_segment(0, layer=0, tool_id=2, n_pts=400, v_mm_s=20.0, rho=0.186),
        _make_segment(400, layer=1, tool_id=2, n_pts=120, v_mm_s=20.0, rho=0.3937),
        _make_segment(520, layer=1, tool_id=1, n_pts=120, v_mm_s=10.0, rho=1.0),
        _make_segment(640, layer=2, tool_id=2, n_pts=120, v_mm_s=20.0, rho=0.3937),
        _make_segment(760, layer=3, tool_id=2, n_pts=120, v_mm_s=20.0, rho=0.4238),
    ]
    npz_path = tmp_path / "exp3_like.npz"
    _save_npz(npz_path, _concat_segments(segs))

    est = estimate_baseline_params_from_npz(str(npz_path))
    assert est is not None
    assert est.dt_s == pytest.approx(0.004)
    assert est.resin is not None
    assert est.resin.layer_scope == "L1..L2"
    assert est.resin.v_nom_mm_s == pytest.approx(20.0, rel=1e-3)
    assert est.resin.rho_mm_per_mm == pytest.approx(0.3937, rel=1e-3)
    assert est.resin.rate_mm_per_s == pytest.approx(7.874, rel=1e-3)
    assert est.fiber is not None
    assert est.fiber.rate_mm_per_s == pytest.approx(10.0, rel=1e-3)
    assert est.fiber.rho_mm_per_mm == pytest.approx(1.0, rel=1e-3)
    assert est.recommended_max_v_tool2_mm_s == pytest.approx(34.0)

    params = est.to_launch_params()
    assert params["uniform_rate_tool1_mm_per_s"] == "10.0"
    assert params["uniform_rate_tool2_mm_per_s"] == "7.874"
    assert params["speed_adaptive_rho_tool1"] == "1.0"
    assert params["speed_adaptive_rho_tool2"] == "0.3937"
    assert params["speed_adaptive_max_v_tool2_mm_s"] == "34.0"
    for val in params.values():
        assert "." in val


def test_estimate_supports_chunked_part_npz_files(tmp_path):
    part0 = _concat_segments([
        _make_segment(0, layer=0, tool_id=2, n_pts=100, v_mm_s=10.0, rho=0.395),
        _make_segment(100, layer=1, tool_id=2, n_pts=100, v_mm_s=10.0, rho=0.395),
    ])
    part1 = _concat_segments([
        _make_segment(200, layer=2, tool_id=2, n_pts=100, v_mm_s=10.0, rho=0.395),
        _make_segment(300, layer=2, tool_id=1, n_pts=80, v_mm_s=10.0, rho=1.0),
    ])
    _save_npz(tmp_path / "job_part0.npz", part0)
    _save_npz(tmp_path / "job_part1.npz", part1)

    est = estimate_baseline_params_from_npz(str(tmp_path / "job.npz"))
    assert est is not None
    assert len(est.resolved_files) == 2
    assert est.resin is not None
    assert est.resin.rate_mm_per_s == pytest.approx(3.95, rel=1e-3)
    assert est.recommended_max_v_tool2_mm_s == pytest.approx(17.0)
    assert est.fiber is not None
    assert est.fiber.rate_mm_per_s == pytest.approx(10.0, rel=1e-3)


def test_compute_safe_resin_max_v_respects_floor_and_stepper_ceiling():
    assert compute_safe_resin_max_v(10.0, 0.395) == pytest.approx(17.0)
    assert compute_safe_resin_max_v(20.0, 0.3937) == pytest.approx(34.0)
    # At 40 mm/s and rho=0.5, 1.7*40=68 exceeds 17.0/0.5=34.0 stepper safety ceiling.
    assert compute_safe_resin_max_v(40.0, 0.5) == pytest.approx(34.0)


def test_plugin_syncs_extrude_scale_and_baseline_autofill_with_override_reset(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    rclpy = pytest.importorskip("rclpy")
    from rcl_interfaces.msg import SetParametersResult
    from python_qt_binding import QtCore, QtWidgets
    from my_project_ui.ui_panel import MyProjectUiPlugin

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    did_init = False
    if not rclpy.ok():
        rclpy.init(args=None)
        did_init = True

    reject_next = {"enabled": False}

    class _DummyContext(QtCore.QObject):
        def __init__(self, node):
            super().__init__()
            self.node = node
            self.widgets = []

        def serial_number(self):
            return 1

        def add_widget(self, w):
            self.widgets.append(w)

    ui_node = rclpy.create_node("test_ui_baseline_sync")
    uart_mock = rclpy.create_node("uart_node")
    uart_mock.declare_parameter("extrude_scale", 1.0)

    def _cb(_params):
        if reject_next["enabled"]:
            reject_next["enabled"] = False
            return SetParametersResult(successful=False, reason="rejected")
        return SetParametersResult(successful=True)

    uart_mock.add_on_set_parameters_callback(_cb)
    plugin = None
    try:
        context = _DummyContext(ui_node)
        plugin = MyProjectUiPlugin(context)
        w = plugin._widget
        deadline = time.monotonic() + 5.0
        while not plugin._param_client.service_is_ready():
            assert time.monotonic() < deadline, "mock /uart_node/set_parameters not ready"
            rclpy.spin_once(uart_mock, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()

        # Live extrude_scale=0.8 must persist into _launch_params for relaunch.
        w._extrude_scale_input.setText("0.8")
        w._extrude_scale_apply.click()
        deadline = time.monotonic() + 5.0
        while w._extrude_scale_value.text() != "0.800":
            assert time.monotonic() < deadline, (
                f"timed out waiting for 0.800, got value={w._extrude_scale_value.text()!r}, "
                f"status={w._extrude_scale_status.text()!r}"
            )
            rclpy.spin_once(uart_mock, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()
        assert float(plugin._launch_params["extrude_scale"]) == pytest.approx(0.8)

        # Rejected submit must NOT mutate _launch_params["extrude_scale"].
        reject_next["enabled"] = True
        w._extrude_scale_input.setText("1.5")
        w._extrude_scale_apply.click()
        deadline = time.monotonic() + 5.0
        while w._extrude_scale_status.text() != "rejected":
            assert time.monotonic() < deadline, (
                f"timed out waiting for rejected, status={w._extrude_scale_status.text()!r}"
            )
            rclpy.spin_once(uart_mock, timeout_sec=0.05)
            rclpy.spin_once(ui_node, timeout_sec=0.05)
            app.processEvents()
        assert float(plugin._launch_params["extrude_scale"]) == pytest.approx(0.8)

        # Launch parameter edits sync the live scale label back on relaunch / settings accept.
        plugin._launch_params["extrude_scale"] = "0.95"
        plugin._sync_extrude_scale_display()
        assert w._extrude_scale_value.text() == "0.950"
        plugin._launch_params["extrude_scale"] = "0.8"
        plugin._sync_extrude_scale_display()
        assert w._extrude_scale_value.text() == "0.800"

        # Auto-prefill on 20 mm/s NPZ
        npz20 = tmp_path / "run20.npz"
        _save_npz(npz20, _concat_segments([
            _make_segment(0, 0, 2, 100, 20.0, 0.186),
            _make_segment(100, 1, 2, 120, 20.0, 0.394),
            _make_segment(220, 1, 1, 100, 10.0, 1.0),
            _make_segment(320, 2, 2, 100, 20.0, 0.424),
        ]))
        plugin._sync_baseline_params_from_npz(str(npz20))
        assert float(plugin._launch_params["uniform_rate_tool2_mm_per_s"]) == pytest.approx(7.88, rel=1e-2)
        assert float(plugin._launch_params["speed_adaptive_max_v_tool2_mm_s"]) == pytest.approx(34.0)

        # Launch notice must surface scaled resin uniform rate.
        plugin._launch_params["dispatch_policy"] = "uniform_feedforward"
        notice = plugin._launch_npz_notice(str(npz20), "selected", None, None, None, "ok")
        assert "extrude_scale): 0.800" in notice
        assert "NPZ自动识别" in notice
        assert "乘倍率后实际=" in notice

        # Manual override stays pinned for the same NPZ, resets on a new NPZ.
        plugin._launch_params["uniform_rate_tool2_mm_per_s"] = "8.5"
        plugin._manual_baseline_override_keys.add("uniform_rate_tool2_mm_per_s")
        plugin._sync_baseline_params_from_npz(str(npz20), force=True)
        assert plugin._launch_params["uniform_rate_tool2_mm_per_s"] == "8.5"

        npz10 = tmp_path / "run10.npz"
        _save_npz(npz10, _concat_segments([
            _make_segment(0, 0, 2, 100, 10.0, 0.395),
            _make_segment(100, 1, 2, 120, 10.0, 0.395),
            _make_segment(220, 2, 2, 100, 10.0, 0.395),
        ]))
        plugin._sync_baseline_params_from_npz(str(npz10))
        assert float(plugin._launch_params["uniform_rate_tool2_mm_per_s"]) == pytest.approx(3.95, rel=1e-2)
        assert float(plugin._launch_params["speed_adaptive_max_v_tool2_mm_s"]) == pytest.approx(17.0)
    finally:
        if plugin is not None:
            plugin.shutdown_plugin()
        uart_mock.destroy_node()
        ui_node.destroy_node()
        if did_init and rclpy.ok():
            rclpy.shutdown()
