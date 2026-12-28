"""Regression tests for collision-safe, Z-monotonic startup resin compensation."""

from __future__ import annotations

import numpy as np
import pytest

from path_processing_core.local_injector import inject_npz
from path_processing_core.npz_exporter import export_npz
from path_processing_core.rsi_validation import validate_final_npz
from path_processing_core.types import (
    ExtrudeWait,
    MCommand,
    MoveCommand,
    Position,
    ResetECommand,
)


def _startup_resin_commands(
    *,
    start_xy: tuple[float, float] = (0.0, 0.0),
    first_z: float = 0.5,
    reset_after_travel: bool = True,
):
    sx, sy = start_xy
    p_origin = Position(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    p_first = Position(sx, sy, first_z, 0.0, 0.0, 0.0)
    p_prime_end = Position(sx + 80.0, sy, first_z, 0.0, 0.0, 0.0)
    p_part_0 = Position(35.0, 95.0, 0.25, 0.0, 0.0, 0.0)
    p_part_1 = Position(135.0, 95.0, 0.25, 0.0, 0.0, 0.0)

    cmds = [
        MCommand(type="M_COMMAND", code="M106", params={"S": 255.0}, line=0, layer=0, subtype="TRAVEL", raw="M106", tool=1),
        MCommand(type="M_COMMAND", code="M104", params={"S": 240.0}, line=1, layer=0, subtype="TRAVEL", raw="M104 S240", tool=1),
    ]
    if not reset_after_travel:
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=2, layer=0, subtype="TRAVEL", raw="G92 E0"))
    cmds.append(
        MoveCommand(
            type="TRAVEL",
            cmd="G0",
            start_pos=p_origin,
            pos=p_first,
            e_val=0.0,
            delta_e=0.0,
            feedrate=1200.0,
            line=3,
            layer=0,
            subtype="TRAVEL",
            raw="external_npz_start_xy_travel",
        )
    )
    if reset_after_travel:
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=4, layer=0, subtype="TRAVEL", raw="G92 E0"))
    cmds.extend([
        ExtrudeWait(type="EXTRUDE_WAIT", wait_sec=0.4, delta_e=5.0, feedrate=600.0, line=5, layer=0, subtype="RESIN_PRINT", raw="prime"),
        MoveCommand(
            type="PRINT",
            cmd="G1",
            start_pos=p_first,
            pos=p_prime_end,
            e_val=25.0,
            delta_e=20.0,
            feedrate=600.0,
            line=6,
            layer=0,
            subtype="RESIN_PRINT",
            raw="external_npz_primeline",
        ),
        MoveCommand(
            type="TRAVEL",
            cmd="G0",
            start_pos=p_prime_end,
            pos=p_part_0,
            e_val=25.0,
            delta_e=0.0,
            feedrate=1200.0,
            line=7,
            layer=0,
            subtype="TRAVEL",
            raw="to_part",
        ),
        MoveCommand(
            type="PRINT",
            cmd="G1",
            start_pos=p_part_0,
            pos=p_part_1,
            e_val=55.0,
            delta_e=30.0,
            feedrate=600.0,
            line=8,
            layer=0,
            subtype="RESIN_PRINT",
            raw="part_layer0",
        ),
    ])
    return cmds


def _move_vocab(data) -> dict[str, int]:
    return {
        k.decode().rstrip("\x00"): int(v)
        for k, v in zip(data["move_type_vocab_keys"], data["move_type_vocab_vals"])
    }


def _print_z_values(data) -> np.ndarray:
    mv = _move_vocab(data)
    mask = (data["event_flag"] == 0) & np.isin(data["move_type"], [mv["PRINT"], mv["PRINT_FIT"]])
    return data["z64"][mask]


@pytest.mark.parametrize("reset_after_travel", [True, False])
def test_origin_startup_merges_layer_height_and_negative_comp_without_upward_bounce(
    tmp_path, reset_after_travel
):
    base = tmp_path / "base.npz"
    direct = tmp_path / "direct.npz"
    injected = tmp_path / "injected.npz"
    cmds = _startup_resin_commands(start_xy=(0.0, 0.0), first_z=0.5, reset_after_travel=reset_after_travel)

    export_npz(cmds, str(base), dt=0.004, default_feed_mm_s=20.0, resin_z_print_compensation_mm=0.0)
    export_npz(cmds, str(direct), dt=0.004, default_feed_mm_s=20.0, resin_z_print_compensation_mm=-30.5)
    inject_npz(base, injected, resin_z_print_compensation_mm=-30.5)

    assert validate_final_npz(direct)["ok"]
    assert validate_final_npz(injected)["ok"]

    with np.load(base, allow_pickle=False) as db, np.load(direct, allow_pickle=False) as dd, np.load(injected, allow_pickle=False) as di:
        mv = _move_vocab(di)
        first_print = int(np.flatnonzero((di["event_flag"] == 0) & np.isin(di["move_type"], [mv["PRINT"], mv["PRINT_FIT"]]))[0])
        startup_z = di["z64"][:first_print]
        # Must descend monotonically from 0.0 to -30.0 with zero upward excursion.
        assert float(np.max(startup_z)) <= 1e-9
        assert float(startup_z[-1]) == pytest.approx(-30.0, abs=1e-9)
        assert np.all(np.diff(startup_z) <= 1e-9)

        # Print Z heights must equal exact base print Z + compensation (-30.5).
        np.testing.assert_allclose(_print_z_values(di), _print_z_values(db) - 30.5, rtol=0.0, atol=1e-9)
        np.testing.assert_allclose(_print_z_values(dd), _print_z_values(di), rtol=0.0, atol=1e-9)

        # Direct export and local injection must match trajectory arrays exactly.
        for key in ("x", "y", "z", "a", "b", "c", "e", "tool_id", "move_type", "event_flag", "event_type", "path_id"):
            assert np.array_equal(dd[key], di[key]), key


def test_nonzero_xy_startup_travels_horizontally_at_zero_then_descends(tmp_path):
    base = tmp_path / "base_xy.npz"
    direct = tmp_path / "direct_xy.npz"
    injected = tmp_path / "injected_xy.npz"
    cmds = _startup_resin_commands(start_xy=(20.0, -10.0), first_z=0.5, reset_after_travel=False)

    export_npz(cmds, str(base), dt=0.004, default_feed_mm_s=20.0, resin_z_print_compensation_mm=0.0)
    export_npz(cmds, str(direct), dt=0.004, default_feed_mm_s=20.0, resin_z_print_compensation_mm=-30.5)
    inject_npz(base, injected, resin_z_print_compensation_mm=-30.5)

    assert validate_final_npz(direct)["ok"]
    assert validate_final_npz(injected)["ok"]

    with np.load(base, allow_pickle=False) as db, np.load(direct, allow_pickle=False) as dd, np.load(injected, allow_pickle=False) as di:
        mv = _move_vocab(di)
        first_print = int(np.flatnonzero((di["event_flag"] == 0) & np.isin(di["move_type"], [mv["PRINT"], mv["PRINT_FIT"]]))[0])
        sx = di["x64"][:first_print]
        sy = di["y64"][:first_print]
        sz = di["z64"][:first_print]
        # Never lifts above Z=0.0 before descending.
        assert float(np.max(sz)) <= 1e-9
        # Reaches target XY while still at safe height Z=0.0 before descending.
        at_target_xy = np.isclose(sx, 20.0, atol=1e-4) & np.isclose(sy, -10.0, atol=1e-4)
        descending = sz < -1e-4
        assert np.any(at_target_xy & np.isclose(sz, 0.0, atol=1e-4))
        assert np.all(at_target_xy[descending])
        assert float(sz[-1]) == pytest.approx(-30.0, abs=1e-9)

        np.testing.assert_allclose(_print_z_values(di), _print_z_values(db) - 30.5, rtol=0.0, atol=1e-9)
        for key in ("x", "y", "z", "move_type", "event_flag", "path_id"):
            assert np.array_equal(dd[key], di[key]), key


def test_repeated_resin_re_injection_and_exact_cancellation_are_idempotent(tmp_path):
    base = tmp_path / "base.npz"
    inj_305 = tmp_path / "inj_305.npz"
    inj_310 = tmp_path / "inj_310.npz"
    inj_zero_net = tmp_path / "inj_zero_net.npz"
    inj_back_0 = tmp_path / "inj_back_0.npz"
    inj_again_305 = tmp_path / "inj_again_305.npz"
    cmds = _startup_resin_commands(start_xy=(0.0, 0.0), first_z=0.5, reset_after_travel=True)

    export_npz(cmds, str(base), dt=0.004, default_feed_mm_s=20.0, resin_z_print_compensation_mm=0.0)
    inject_npz(base, inj_305, resin_z_print_compensation_mm=-30.5)
    inject_npz(inj_305, inj_310, resin_z_print_compensation_mm=-31.0)
    # Exact cancellation: first_z (+0.5) + comp (-0.5) == 0.0 (zero net startup move).
    inject_npz(inj_310, inj_zero_net, resin_z_print_compensation_mm=-0.5)
    inject_npz(inj_zero_net, inj_back_0, resin_z_print_compensation_mm=0.0)
    inject_npz(inj_back_0, inj_again_305, resin_z_print_compensation_mm=-30.5)

    for p in (inj_305, inj_310, inj_zero_net, inj_back_0, inj_again_305):
        assert validate_final_npz(p)["ok"]

    with np.load(inj_305, allow_pickle=False) as d1, np.load(inj_again_305, allow_pickle=False) as d2, np.load(base, allow_pickle=False) as db, np.load(inj_zero_net, allow_pickle=False) as dz:
        np.testing.assert_allclose(_print_z_values(dz), _print_z_values(db) - 0.5, rtol=0.0, atol=1e-9)
        for key in ("x", "y", "z", "a", "b", "c", "e", "tool_id", "move_type", "event_flag", "event_type"):
            assert np.array_equal(d1[key], d2[key]), key
