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


def test_speed_adaptive_checkbox_is_adjacent_to_uniform_and_unchecked_by_default():
    src = _ui()

    assert "self._uniform_baseline_check = QtWidgets.QCheckBox(" in src
    assert "self._speed_adaptive_baseline_check = QtWidgets.QCheckBox(" in src
    assert '"chkSpeedAdaptiveBaseline"' in src
    assert "self._speed_adaptive_baseline_check.setChecked(False)" in src
    assert "self._widget._speed_adaptive_baseline_check.toggled.connect(" in src
    assert "self._on_speed_adaptive_baseline_toggled" in src

    # Placed directly adjacent to uniform_feedforward inside launch_inner.
    launch_block = src.split("baseline_row = QtWidgets.QHBoxLayout()", 1)[1].split(
        "self._export_box = export_box", 1
    )[0]
    assert "launch_inner.addLayout(baseline_row)" in launch_block
    assert "launch_inner.addLayout(speed_adaptive_row)" in launch_block
    assert launch_block.index("launch_inner.addLayout(baseline_row)") < launch_block.index(
        "launch_inner.addLayout(speed_adaptive_row)"
    )


def test_speed_adaptive_toggle_is_mutually_exclusive_and_passed_at_launch():
    src = _ui()
    launch = _launch()

    for name, default in (
        ("speed_adaptive_rho_tool1", "1.0"),
        ("speed_adaptive_rho_tool2", "0.395"),
        ("speed_adaptive_filter_mode", "vec_ema"),
        ("speed_adaptive_ema_alpha", "0.25"),
        ("speed_adaptive_deadband_mm_s", "0.8"),
        ("speed_adaptive_max_v_mm_s", "30.0"),
        ("speed_adaptive_dt_max_s", "0.05"),
        ("speed_adaptive_stationary_e_mode", "passthrough"),
    ):
        assert f'("{name}", "{default}"' in src
        assert f'"{name}",' in launch
        assert f'default_value="{default}"' in launch

    sa_toggle = src.split("def _on_speed_adaptive_baseline_toggled", 1)[1].split(
        "\n    def ", 1
    )[0]
    assert 'self._launch_params["dispatch_policy"] = "speed_adaptive"' in sa_toggle
    assert "self._widget._uniform_baseline_check.setChecked(False)" in sa_toggle
    assert 'self._launch_params["dispatch_policy"] = "seq_bound"' in sa_toggle

    uni_toggle = src.split("def _on_uniform_baseline_toggled", 1)[1].split(
        "\n    def ", 1
    )[0]
    assert "self._widget._speed_adaptive_baseline_check.setChecked(False)" in uni_toggle
    assert 'self._launch_params["dispatch_policy"] = "uniform_feedforward"' in uni_toggle

    settings = src.split("def _on_launch_settings", 1)[1].split(
        "def _on_gcode_path_changed_sync", 1
    )[0]
    assert "self._sync_dispatch_policy_checkboxes()" in settings
