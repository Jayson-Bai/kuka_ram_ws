"""Tests for Plan B post-CUT fiber->resin safe-lift deduplication in host Core."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from path_processing_core.local_injector import _rotated_reference_offsets, inject_npz
from path_processing_core.npz_exporter import export_npz
from path_processing_core.rsi_validation import validate_final_npz
from path_processing_core.types import (
    ExtrudeWait,
    MCommand,
    MoveCommand,
    Position,
    ResetECommand,
    ToolChangeCommand,
)


def _p(x, y, z, a=0.0, b=0.0, c=0.0):
    return Position(x, y, z, a, b, c)


def _move(kind, start, end, line, layer, subtype, raw=""):
    return MoveCommand(
        kind,
        "G0" if kind == "TRAVEL" else "G1",
        start,
        end,
        1.0 if kind == "PRINT" else 0.0,
        1.0 if kind == "PRINT" else 0.0,
        600.0,
        line,
        layer=layer,
        subtype=subtype,
        raw=raw,
    )


def _read(path: Path) -> dict[str, np.ndarray]:
    with np.load(path, allow_pickle=False) as f:
        return {k: f[k].copy() for k in f.files}


def _vocab(data: dict[str, np.ndarray], name: str) -> dict[int, str]:
    return {
        int(v): k.decode("utf-8").rstrip("\x00")
        for k, v in zip(data[f"{name}_vocab_keys"], data[f"{name}_vocab_vals"])
    }


def _dual_material_cut_commands(*, curved: bool = False):
    if not curved:
        return [
            _move("TRAVEL", _p(0, 0, 0.0), _p(0, 0, 0.5), 0, 0, "TRAVEL", raw="external_npz_start_xy_travel"),
            _move("PRINT", _p(0, 0, 0.5), _p(10, 0, 0.5), 1, 0, "RESIN_PRINT"),
            ResetECommand("RESET_E", 0.0, 2, layer=0, subtype="RESIN_PRINT"),
            ExtrudeWait("EXTRUDE_WAIT", 0.004, 0.0, 600.0, 3, layer=0, subtype="RESIN_PRINT", raw="external_npz_reset_anchor"),
            ToolChangeCommand("TOOL_CHANGE", 0, 4, layer=0, subtype="FIBER_PRINT"),
            ResetECommand("RESET_E", 0.0, 5, layer=0, subtype="FIBER_PRINT"),
            _move("TRAVEL", _p(10, 0, 0.5), _p(2, 5, 0.6), 6, 0, "TRAVEL", raw="external_npz_travel"),
            _move("PRINT", _p(2, 5, 0.6), _p(12, 5, 0.6), 7, 0, "FIBER_PRINT"),
            MCommand("M_COMMAND", "CUT", {"P": 1.0}, 8, layer=0, subtype="FIBER_PRINT", raw="external_npz_cut"),
            ResetECommand("RESET_E", 0.0, 9, layer=0, subtype="FIBER_PRINT"),
            ExtrudeWait("EXTRUDE_WAIT", 0.004, 0.0, 600.0, 10, layer=0, subtype="FIBER_PRINT", raw="external_npz_reset_anchor"),
            ToolChangeCommand("TOOL_CHANGE", 1, 11, layer=1, subtype="RESIN_PRINT"),
            ResetECommand("RESET_E", 0.0, 12, layer=1, subtype="RESIN_PRINT"),
            _move("TRAVEL", _p(12, 5, 0.6), _p(0, 10, 1.0), 13, 1, "TRAVEL", raw="external_npz_travel"),
            _move("PRINT", _p(0, 10, 1.0), _p(10, 10, 1.0), 14, 1, "RESIN_PRINT"),
        ]
    # Curved: Layer 0 resin crest reaches z=3.0; fiber ends in valley z=1.0 with B=15 deg.
    return [
        _move("TRAVEL", _p(0, 0, 0.0), _p(0, 0, 1.0), 0, 0, "TRAVEL", raw="external_npz_start_xy_travel"),
        _move("PRINT", _p(0, 0, 1.0, 0, 10, 0), _p(10, 0, 3.0, 0, 0, 0), 1, 0, "RESIN_PRINT"),
        _move("PRINT", _p(10, 0, 3.0, 0, 0, 0), _p(20, 0, 1.0, 0, -10, 0), 2, 0, "RESIN_PRINT"),
        ResetECommand("RESET_E", 0.0, 3, layer=0, subtype="RESIN_PRINT"),
        ExtrudeWait("EXTRUDE_WAIT", 0.004, 0.0, 600.0, 4, layer=0, subtype="RESIN_PRINT", raw="external_npz_reset_anchor"),
        ToolChangeCommand("TOOL_CHANGE", 0, 5, layer=0, subtype="FIBER_PRINT"),
        ResetECommand("RESET_E", 0.0, 6, layer=0, subtype="FIBER_PRINT"),
        _move("TRAVEL", _p(20, 0, 1.0, 0, -10, 0), _p(10, 5, 2.8, 0, 0, 0), 7, 0, "TRAVEL", raw="external_npz_travel"),
        _move("PRINT", _p(10, 5, 2.8, 0, 0, 0), _p(20, 5, 1.0, 0, 15, 0), 8, 0, "FIBER_PRINT"),
        MCommand("M_COMMAND", "CUT", {"P": 1.0}, 9, layer=0, subtype="FIBER_PRINT", raw="external_npz_cut"),
        ResetECommand("RESET_E", 0.0, 10, layer=0, subtype="FIBER_PRINT"),
        ExtrudeWait("EXTRUDE_WAIT", 0.004, 0.0, 600.0, 11, layer=0, subtype="FIBER_PRINT", raw="external_npz_reset_anchor"),
        ToolChangeCommand("TOOL_CHANGE", 1, 12, layer=1, subtype="RESIN_PRINT"),
        ResetECommand("RESET_E", 0.0, 13, layer=1, subtype="RESIN_PRINT"),
        _move("TRAVEL", _p(20, 5, 1.0, 0, 15, 0), _p(0, 10, 1.5, 0, 10, 0), 14, 1, "TRAVEL", raw="external_npz_travel"),
        _move("PRINT", _p(0, 10, 1.5, 0, 10, 0), _p(10, 10, 3.5, 0, 0, 0), 15, 1, "RESIN_PRINT"),
    ]


@pytest.mark.parametrize(
    ("cut_lift", "safe_lift", "expect_pre"),
    [
        (20.0, 20.0, False),
        (10.0, 20.0, True),
        (25.0, 20.0, False),
    ],
)
def test_post_cut_dedup_direct_matches_injection_and_passes_rsi_validation(
    tmp_path: Path, cut_lift: float, safe_lift: float, expect_pre: bool
):
    offset = (-0.34, -0.24, 3.25)
    resin_z = -33.3
    base = tmp_path / "base.npz"
    direct = tmp_path / "direct.npz"
    injected = tmp_path / "injected.npz"
    common = dict(
        enable_extrude_wait=True,
        external_npz_cut_absolute_e=True,
        cut_retract_delay_s=0.05,
        cut_travel_delay_s=0.05,
    )
    export_npz(
        _dual_material_cut_commands(curved=False),
        str(base),
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        **common,
    )
    export_npz(
        _dual_material_cut_commands(curved=False),
        str(direct),
        tool_offset=offset,
        resin_z_print_compensation_mm=resin_z,
        cut_lift_mm=cut_lift,
        tool_change_safe_lift_mm=safe_lift,
        **common,
    )
    inject_npz(
        base,
        injected,
        tool_offset=offset,
        resin_z_print_compensation_mm=resin_z,
        cut_lift_mm=cut_lift,
        tool_change_safe_lift_mm=safe_lift,
        storage_mode="memory",
    )

    report = validate_final_npz(injected)
    assert report["ok"] is True

    exp, act = _read(direct), _read(injected)
    assert exp.keys() == act.keys()
    for key in exp:
        if key == "core_injection_manifest":
            continue
        elif key in {"x64", "y64", "z64", "a64", "b64", "c64", "e64"}:
            assert np.allclose(exp[key], act[key], rtol=0.0, atol=1e-11), key
        elif np.issubdtype(exp[key].dtype, np.floating):
            assert np.allclose(exp[key], act[key], rtol=0.0, atol=1e-5), key
        else:
            assert np.array_equal(exp[key], act[key]), key

    events = _vocab(act, "event_type")
    roles = _vocab(act, "core_injection_role")
    role_names = np.asarray([roles[int(v)] for v in act["core_injection_role"]])
    event_names = np.asarray([
        events[int(v)] if int(act["event_flag"][i]) else ""
        for i, v in enumerate(act["event_type"])
    ])
    tc_ev = int(np.flatnonzero(event_names == "tool_change_resin")[0])
    tc_bid = int(act["core_injection_block_id"][tc_ev])
    pre_idx = np.flatnonzero(
        (act["core_injection_block_id"] == tc_bid) & (role_names == "tool_change_pre")
    )
    assert (pre_idx.size > 0) == expect_pre

    expected_z = 0.6 + resin_z + offset[2] + max(cut_lift, safe_lift)
    assert float(act["z64"][tc_ev]) == pytest.approx(expected_z, abs=1e-9)


def test_post_cut_dedup_repeat_injection_and_legacy_manifest_fallback(tmp_path: Path):
    base = tmp_path / "base.npz"
    legacy = tmp_path / "legacy_base.npz"
    step1 = tmp_path / "step1.npz"
    step2 = tmp_path / "step2.npz"
    legacy_out = tmp_path / "legacy_out.npz"
    export_npz(
        _dual_material_cut_commands(curved=False),
        str(base),
        enable_extrude_wait=True,
        external_npz_cut_absolute_e=True,
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        cut_retract_delay_s=0.05,
        cut_travel_delay_s=0.05,
    )
    # Round-trip repeat injection: cut_lift 20 -> 10 -> 20.
    inject_npz(
        base,
        step1,
        tool_offset=(-0.34, -0.24, 3.25),
        resin_z_print_compensation_mm=-33.3,
        cut_lift_mm=10.0,
        tool_change_safe_lift_mm=20.0,
        storage_mode="memory",
    )
    assert validate_final_npz(step1)["ok"] is True
    inject_npz(
        step1,
        step2,
        tool_offset=(-0.34, -0.24, 3.25),
        resin_z_print_compensation_mm=-33.3,
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        storage_mode="memory",
    )
    assert validate_final_npz(step2)["ok"] is True

    # Strip new metadata keys to verify legacy base NPZ fallback scanning.
    raw = _read(base)
    manifest = json.loads(str(raw["core_injection_manifest"].item()))
    for blk in manifest["blocks"]:
        blk.pop("after_fiber_cut", None)
        blk.pop("printed_max_ref_z", None)
    raw["core_injection_manifest"] = np.array(
        json.dumps(manifest, ensure_ascii=False, separators=(",", ":"))
    )
    np.savez_compressed(legacy, **raw)
    inject_npz(
        legacy,
        legacy_out,
        tool_offset=(-0.34, -0.24, 3.25),
        resin_z_print_compensation_mm=-33.3,
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        storage_mode="memory",
    )
    assert validate_final_npz(legacy_out)["ok"] is True

    d_step2 = _read(step2)
    d_legacy = _read(legacy_out)
    assert np.allclose(d_step2["z64"], d_legacy["z64"], rtol=0.0, atol=1e-9)


def test_curved_valley_post_cut_injection_tops_up_for_crest_and_pose_rotation(
    tmp_path: Path,
):
    offset = np.asarray([-0.34, -0.24, 3.25], dtype=np.float64)
    resin_z = -33.3
    base = tmp_path / "curved_base.npz"
    injected = tmp_path / "curved_injected.npz"
    export_npz(
        _dual_material_cut_commands(curved=True),
        str(base),
        enable_extrude_wait=True,
        external_npz_cut_absolute_e=True,
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        cut_retract_delay_s=0.05,
        cut_travel_delay_s=0.05,
    )
    inject_npz(
        base,
        injected,
        tool_offset=tuple(offset),
        resin_z_print_compensation_mm=resin_z,
        cut_lift_mm=20.0,
        tool_change_safe_lift_mm=20.0,
        storage_mode="memory",
    )
    report = validate_final_npz(injected)
    assert report["ok"] is True

    data = _read(injected)
    events = _vocab(data, "event_type")
    event_names = np.asarray([
        events[int(v)] if int(data["event_flag"][i]) else ""
        for i, v in enumerate(data["event_type"])
    ])
    cut_ev = int(np.flatnonzero(event_names == "cut")[0])
    tc_ev = int(np.flatnonzero(event_names == "tool_change_resin")[0])

    # Layer 0 crest is z=3.0; at tool_change_resin (ABC=0,0,0), both fiber and
    # resin heads must clear 3.0 + 20.0 = 23.0 -> machine Z >= 3.0 + resin_z + oz + 20.0.
    expected_z = 3.0 + resin_z + offset[2] + 20.0
    assert float(data["z64"][tc_ev]) == pytest.approx(expected_z, abs=1e-9)
    # CUT peak to tool_change_resin must be monotonically non-decreasing.
    cut_peak = cut_ev + int(np.argmax(data["z64"][cut_ev:tc_ev]))
    assert np.all(np.diff(data["z64"][cut_peak : tc_ev + 1]) >= -1e-9)
    # Fiber valley endpoint actually received the rotated offset (not flat).
    rot_z = float(_rotated_reference_offsets(np.array([0.0]), np.array([15.0]), np.array([0.0]), offset)[0, 2])
    assert float(data["z64"][cut_ev]) == pytest.approx(1.0 + resin_z + rot_z, abs=1e-6)
