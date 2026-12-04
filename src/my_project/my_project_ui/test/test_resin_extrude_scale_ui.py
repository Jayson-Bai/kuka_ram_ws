from pathlib import Path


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
