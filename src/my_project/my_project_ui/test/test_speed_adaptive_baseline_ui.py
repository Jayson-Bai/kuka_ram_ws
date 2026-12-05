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


def test_dispatch_policy_uses_three_way_dropdown_and_active_label():
    src = _ui()

    assert "self._dispatch_policy_combo = QtWidgets.QComboBox()" in src
    assert '"cmbDispatchPolicy"' in src
    assert '"seq_bound"' in src
    assert '"uniform_feedforward"' in src
    assert '"speed_adaptive"' in src
    assert "self._dispatch_policy_combo.setCurrentIndex(0)" in src
    assert "self._active_dispatch_policy_label = QtWidgets.QLabel(" in src
    assert '"lblActiveDispatchPolicy"' in src
    assert "self._widget._dispatch_policy_combo.currentIndexChanged.connect(" in src
    assert "self._on_dispatch_policy_changed" in src
    assert "self._uniform_baseline_check" not in src
    assert "self._speed_adaptive_baseline_check" not in src


def test_speed_adaptive_defaults_match_v3_and_sync_with_launch():
    src = _ui()
    launch = _launch()

    for name, default in (
        ("speed_adaptive_rho_tool1", "1.0"),
        ("speed_adaptive_rho_tool2", "0.395"),
        ("speed_adaptive_filter_mode", "vec_ema"),
        ("speed_adaptive_ema_alpha", "0.25"),
        ("speed_adaptive_deadband_mm_s", "0.8"),
        ("speed_adaptive_max_v_mm_s", "17.0"),
        ("speed_adaptive_dt_max_s", "0.05"),
        ("speed_adaptive_stationary_e_mode", "passthrough"),
    ):
        assert f'("{name}", "{default}"' in src
        assert f'"{name}",' in launch
        assert f'default_value="{default}"' in launch

    handler = src.split("def _on_dispatch_policy_changed", 1)[1].split(
        "\n    def ", 1
    )[0]
    assert 'self._launch_params["dispatch_policy"] = policy' in handler
    assert 'self._launch_params.setdefault("speed_adaptive_max_v_mm_s", "17.0")' in handler
    assert "self._update_active_dispatch_policy_label(policy, running=False)" in handler

    settings = src.split("def _on_launch_settings", 1)[1].split(
        "def _update_active_dispatch_policy_label", 1
    )[0]
    assert "self._sync_dispatch_policy_selector()" in settings

    do_launch = src.split("def _do_launch", 1)[1].split(
        "def _on_stop_launch", 1
    )[0]
    assert "self._widget._dispatch_policy_combo.setEnabled(False)" in do_launch
    assert "self._update_active_dispatch_policy_label(active_policy, running=True)" in do_launch
