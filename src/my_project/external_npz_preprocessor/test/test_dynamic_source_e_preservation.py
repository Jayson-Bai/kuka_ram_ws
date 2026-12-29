"""Regression tests for preserving piecewise dynamic source E through upper-computer Core."""

from __future__ import annotations

import json
import numpy as np
import pytest

from external_npz_preprocessor.converter import source_job_to_parsed_commands
from external_npz_preprocessor.process_params import ProcessParams, ResinProcessParams
from external_npz_preprocessor.source_npz import load_source_npz
from path_processing_core.npz_exporter import export_npz


def _write_source_npz(path, *, points_r, e_r=None, meta=None):
    arrays = {
        "meta": np.array(json.dumps(meta or {})),
        "layer_0000_R": np.asarray([points_r], dtype=np.float64),
    }
    if e_r is not None:
        arrays["layer_0000_R_E"] = np.asarray([e_r], dtype=np.float64)
    np.savez(path, **arrays)


@pytest.mark.parametrize(
    ("source_e", "expected_total", "expected_first_half", "expected_second_half"),
    [
        ([0.0, 1.0, 3.0], 3.0, 1.0, 2.0),
        ([0.0, 3.0, 9.0], 9.0, 3.0, 6.0),
    ],
)
def test_upper_computer_preserves_piecewise_dynamic_e_through_4ms_export(
    tmp_path, source_e, expected_total, expected_first_half, expected_second_half
):
    src = tmp_path / "src_dynamic_e.npz"
    out = tmp_path / "out_core.npz"
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [10.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 0.0, 0.5, 0.0, 0.0, 0.0],
    ]
    meta = {
        "format": "external_layer_paths_v1",
        "conformal_lattice_path_bridge": {"job_kind": "conformal_honeycomb"},
        "core_processing": {"extrusion_policy": "piecewise_preserve_v1"},
    }
    _write_source_npz(src, points_r=pts, e_r=source_e, meta=meta)

    job = load_source_npz(src)
    assert job.layers[0].resin_paths[0].extrusion is not None
    np.testing.assert_allclose(job.layers[0].resin_paths[0].extrusion, source_e)

    params = ProcessParams(
        resin=ResinProcessParams(
            layer_height_mm=0.5,
            extrusion_scale=1.35,  # Must NOT rescale conformal bridge E a second time
            prime_length_mm=0.0,
            retract_length_mm=0.0,
        ),
        primeline_length_mm=0.0,
        prime_settle_s=0.0,
    )
    commands = source_job_to_parsed_commands(job, params)
    export_npz(commands, str(out), dt=0.004)

    with np.load(out, allow_pickle=False) as data:
        # Exclude primeline (at y=-10) and stationary rows; keep body path at y==0.
        body = (
            (data["event_flag"] == 0)
            & (data["tool_id"] == 2)
            & np.isin(data["move_type"], [1, 3])
            & (np.abs(data["y"]) < 1e-3)
        )
        xs = data["x"][body]
        es = data["e"][body]
        assert len(xs) > 20
        total_e = float(es[-1] - es[0])
        assert total_e == pytest.approx(expected_total, rel=1e-4, abs=1e-4)

        # Midpoint split at x = 10.0 mm preserves the exact 1:2 rate ratio.
        mid_idx = int(np.argmin(np.abs(xs - 10.0)))
        first_half_e = float(es[mid_idx] - es[0])
        second_half_e = float(es[-1] - es[mid_idx])
        assert first_half_e == pytest.approx(expected_first_half, rel=2e-2)
        assert second_half_e == pytest.approx(expected_second_half, rel=2e-2)


def test_piecewise_preserve_v1_missing_e_raises_fail_closed(tmp_path):
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 10.0, 0.5, 0.0, 0.0, 0.0],
    ]
    # Both legacy extrusion_policy and real offline source_e_profile_mode must fail-closed for R and F.
    for meta in (
        {"format": "external_layer_paths_v1", "core_processing": {"extrusion_policy": "piecewise_preserve_v1"}},
        {
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "zero_e_connector_semantics": "print_context_constant_e",
            },
        },
    ):
        src_r = tmp_path / "missing_r_e.npz"
        _write_source_npz(src_r, points_r=pts, e_r=None, meta=meta)
        job_r = load_source_npz(src_r)
        with pytest.raises(ValueError, match="layer_0000_R_E"):
            source_job_to_parsed_commands(job_r, ProcessParams())

        # Missing F_E while R_E is present must also fail-closed with material/layer/path info.
        src_f = tmp_path / "missing_f_e.npz"
        np.savez(
            src_f,
            meta=np.array(json.dumps(meta)),
            layer_0000_R=np.asarray([pts], dtype=np.float64),
            layer_0000_R_E=np.asarray([[0.0, 1.0, 2.0]], dtype=np.float64),
            layer_0000_F=np.asarray([pts], dtype=np.float64),
        )
        job_f = load_source_npz(src_f)
        with pytest.raises(ValueError, match="layer_0000_F_E"):
            source_job_to_parsed_commands(job_f, ProcessParams())

    # Conflicting global declarations must raise explicitly.
    src_conflict = tmp_path / "conflict_meta.npz"
    _write_source_npz(
        src_conflict,
        points_r=pts,
        e_r=[0.0, 1.0, 2.0],
        meta={
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "extrusion_policy": "uniform_legacy",
            },
        },
    )
    with pytest.raises(ValueError, match="conflicting"):
        source_job_to_parsed_commands(load_source_npz(src_conflict), ProcessParams())


def test_short_extrusion_pulse_and_zero_e_span_preserved_under_corner_smoothing(tmp_path):
    """Review §4.4: 0.02 mm pulse before a 5 mm zero-E span + right-angle corner must not smear E."""
    src = tmp_path / "short_pulse.npz"
    out = tmp_path / "short_pulse_out.npz"
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [5.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [10.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [10.02, 0.0, 0.5, 0.0, 0.0, 0.0],
        [15.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 10.0, 0.5, 0.0, 0.0, 0.0],
    ]
    e_vals = [0.0, 0.5, 0.5, 0.51, 0.51, 1.01, 2.01]
    meta = {
        "format": "external_layer_paths_v1",
        "conformal_lattice_path_bridge": {"job_kind": "conformal_honeycomb"},
        "core_processing": {
            "source_e_profile_mode": "piecewise_preserve_v1",
            "zero_e_connector_semantics": "print_context_constant_e",
        },
    }
    _write_source_npz(src, points_r=pts, e_r=e_vals, meta=meta)

    job = load_source_npz(src)
    params = ProcessParams(
        resin=ResinProcessParams(prime_length_mm=0.0, retract_length_mm=0.0),
        primeline_length_mm=0.0,
        prime_settle_s=0.0,
        source_merge_distance_mm=0.04,
    )
    commands = source_job_to_parsed_commands(job, params)
    export_npz(commands, str(out), dt=0.004)

    with np.load(out, allow_pickle=False) as data:
        body = (
            (data["event_flag"] == 0)
            & (data["tool_id"] == 2)
            & np.isin(data["move_type"], [1, 3])
            & (data["y"] >= -1e-3)
        )
        xs = data["x"][body]
        ys = data["y"][body]
        es = data["e"][body]
        assert float(es[-1] - es[0]) == pytest.approx(2.01, rel=1e-4, abs=1e-4)

        leg_x = ys < 0.05
        xs_x = xs[leg_x]
        es_x = es[leg_x] - es[0]
        # Zero-E span [5, 10] stays flat at 0.50; 0.02 mm pulse completes within one 4 ms
        # frame (~0.04 mm) after x=10.02; zero-E span [10.08, 14.95] stays strictly flat at 0.51.
        assert float(np.interp(7.5, xs_x, es_x)) == pytest.approx(0.50, abs=1e-6)
        assert float(np.interp(10.08, xs_x, es_x)) == pytest.approx(0.51, abs=1e-6)
        assert float(np.interp(12.5, xs_x, es_x)) == pytest.approx(0.51, abs=1e-6)
        assert float(np.interp(14.95, xs_x, es_x)) == pytest.approx(0.51, abs=1e-6)
        zero_span_2 = (xs_x >= 10.08) & (xs_x <= 14.95)
        assert np.allclose(es_x[zero_span_2], 0.51, atol=1e-6)


def test_corner_smoothed_polyline_preserves_varying_source_e(tmp_path):
    src = tmp_path / "corner_e.npz"
    out = tmp_path / "corner_out.npz"
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [15.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [15.0, 15.0, 0.5, 0.0, 0.0, 0.0],
    ]
    # First leg (15 mm) deposits 1.5 mm E (0.1/mm); second leg (15 mm) deposits 6.0 mm E (0.4/mm).
    e_vals = [0.0, 1.5, 7.5]
    meta = {
        "format": "external_layer_paths_v1",
        "conformal_lattice_path_bridge": {"job_kind": "conformal_honeycomb"},
        "core_processing": {"extrusion_policy": "piecewise_preserve_v1"},
    }
    _write_source_npz(src, points_r=pts, e_r=e_vals, meta=meta)

    job = load_source_npz(src)
    params = ProcessParams(
        resin=ResinProcessParams(prime_length_mm=0.0, retract_length_mm=0.0),
        primeline_length_mm=0.0,
        prime_settle_s=0.0,
    )
    commands = source_job_to_parsed_commands(job, params)
    export_npz(commands, str(out), dt=0.004)

    with np.load(out, allow_pickle=False) as data:
        body = (
            (data["event_flag"] == 0)
            & (data["tool_id"] == 2)
            & np.isin(data["move_type"], [1, 3])
            & (data["y"] >= -1e-3)
        )
        xs = data["x"][body]
        ys = data["y"][body]
        es = data["e"][body]
        assert float(es[-1] - es[0]) == pytest.approx(7.5, rel=1e-4, abs=1e-4)

        # Sample well away from the blended corner on leg 1 (x in [2, 12], y ~ 0)
        # and leg 2 (x ~ 15, y in [3, 13]).
        leg1 = (ys < 0.05) & (xs >= 2.0) & (xs <= 12.0)
        leg2 = (np.abs(xs - 15.0) < 0.05) & (ys >= 3.0) & (ys <= 13.0)
        rate1 = float(es[leg1][-1] - es[leg1][0]) / float(xs[leg1][-1] - xs[leg1][0])
        rate2 = float(es[leg2][-1] - es[leg2][0]) / float(ys[leg2][-1] - ys[leg2][0])
        assert rate1 == pytest.approx(0.1, rel=2e-2)
        assert rate2 == pytest.approx(0.4, rel=2e-2)


def test_4ms_coasting_window_preserves_dynamic_e_before_coast_and_clamps_tail(tmp_path):
    """Review §7 checklist #3: verify total, local dynamic windows, and tail zero-E coast window in 4 ms NPZ."""
    src = tmp_path / "coast_dyn.npz"
    out = tmp_path / "coast_dyn_out.npz"
    # 30 mm straight line: [0, 15] mm at 0.2/mm (dE=3.0), [15, 25] mm at 0.6/mm (dE=6.0),
    # and [25, 30] mm tail coasting zero-E window (dE=0.0), total=9.0.
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [15.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [25.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [30.0, 0.0, 0.5, 0.0, 0.0, 0.0],
    ]
    e_vals = [0.0, 3.0, 9.0, 9.0]
    meta = {
        "format": "external_layer_paths_v1",
        "conformal_lattice_path_bridge": {"job_kind": "conformal_honeycomb"},
        "core_processing": {
            "source_e_profile_mode": "piecewise_preserve_v1",
            "zero_e_connector_semantics": "print_context_constant_e",
        },
    }
    _write_source_npz(src, points_r=pts, e_r=e_vals, meta=meta)

    job = load_source_npz(src)
    params = ProcessParams(
        resin=ResinProcessParams(
            prime_length_mm=0.0,
            retract_length_mm=0.0,
        ),
        primeline_length_mm=0.0,
        prime_settle_s=0.0,
    )
    commands = source_job_to_parsed_commands(job, params)
    export_npz(commands, str(out), dt=0.004)

    with np.load(out, allow_pickle=False) as data:
        body = (
            (data["event_flag"] == 0)
            & (data["tool_id"] == 2)
            & np.isin(data["move_type"], [1, 3])
            & (data["y"] >= -1e-3)
        )
        xs = data["x"][body]
        es = data["e"][body] - data["e"][body][0]
        assert float(es[-1]) == pytest.approx(9.0, rel=1e-4, abs=1e-4)
        # First window [0, 15] stays at 0.2/mm; middle window [15, 25] stays at 0.6/mm.
        assert float(np.interp(10.0, xs, es)) == pytest.approx(2.0, abs=1e-3)
        assert float(np.interp(15.0, xs, es)) == pytest.approx(3.0, abs=1e-2)
        assert float(np.interp(20.0, xs, es)) == pytest.approx(6.0, abs=1e-3)
        # Tail coasting zero-E window [25.1, 30.0] stays strictly flat at 9.0 mm.
        tail = xs >= 25.1
        assert np.any(tail)
        assert np.allclose(es[tail], 9.0, atol=1e-5)


def test_required_core_capabilities_and_fiber_polyline_policy_fail_closed(tmp_path):
    """V9: Upper-computer source converter must reject offline-only Core capability contracts."""
    pts = [
        [0.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [10.0, 0.0, 0.5, 0.0, 0.0, 0.0],
        [20.0, 0.0, 0.5, 0.0, 0.0, 0.0],
    ]
    e_vals = [0.0, 1.0, 2.0]

    # 1. Full conformal fiber+resin capability declaration from offline kuka_slicer.
    src_fiber = tmp_path / "conformal_fiber_caps.npz"
    _write_source_npz(
        src_fiber,
        points_r=pts,
        e_r=e_vals,
        meta={
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "fiber_geometry_policy": "preserve_polyline",
                "required_core_capabilities": [
                    "explicit_skeleton_arc_e_v1",
                    "fiber_preserve_polyline",
                    "fiber_corner_slowdown",
                    "resin_coasting",
                    "fiber_lead_in_feed",
                ],
                "recommended_runtime_workflow": "offline_core_4ms_base_npz_then_upper_local_injector",
            },
        },
    )
    with pytest.raises(ValueError, match="local_injector") as exc_info:
        source_job_to_parsed_commands(load_source_npz(src_fiber), ProcessParams())
    msg = str(exc_info.value)
    for cap in (
        "explicit_skeleton_arc_e_v1",
        "fiber_preserve_polyline",
        "fiber_corner_slowdown",
        "resin_coasting",
        "fiber_lead_in_feed",
    ):
        assert cap in msg

    # 2. Resin-only conformal source NPZ requiring explicit_skeleton_arc_e_v1 + resin_coasting also fails closed.
    src_resin_only = tmp_path / "conformal_resin_caps.npz"
    _write_source_npz(
        src_resin_only,
        points_r=pts,
        e_r=e_vals,
        meta={
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "required_core_capabilities": ["explicit_skeleton_arc_e_v1", "resin_coasting"],
            },
        },
    )
    with pytest.raises(ValueError, match="explicit_skeleton_arc_e_v1"):
        source_job_to_parsed_commands(load_source_npz(src_resin_only), ProcessParams())

    # 3. fiber_geometry_policy="preserve_polyline" alone (even without list) must fail closed.
    src_policy_only = tmp_path / "conformal_policy_only.npz"
    _write_source_npz(
        src_policy_only,
        points_r=pts,
        e_r=e_vals,
        meta={
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "fiber_geometry_policy": "preserve_polyline",
            },
        },
    )
    with pytest.raises(ValueError, match="fiber_preserve_polyline"):
        source_job_to_parsed_commands(load_source_npz(src_policy_only), ProcessParams())

    # 4. Declaring only supported piecewise_preserve_v1 remains allowed.
    src_supported = tmp_path / "supported_cap.npz"
    _write_source_npz(
        src_supported,
        points_r=pts,
        e_r=e_vals,
        meta={
            "format": "external_layer_paths_v1",
            "core_processing": {
                "source_e_profile_mode": "piecewise_preserve_v1",
                "required_core_capabilities": ["piecewise_preserve_v1"],
            },
        },
    )
    cmds = source_job_to_parsed_commands(load_source_npz(src_supported), ProcessParams())
    assert len(cmds) > 0
