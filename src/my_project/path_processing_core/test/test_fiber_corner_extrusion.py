import json
import math
from pathlib import Path

import numpy as np
import pytest

from path_processing_core.bspline_approximation import GlobalSplinePlanner
from path_processing_core.fiber_corner_extrusion import (
    FiberCornerCompensationConfig,
    active_fiber_corner_config,
    compute_geodesic_window_curvature,
    kuka_abc_tool_normals,
    parse_fiber_corner_config,
)
from path_processing_core.local_injector import inject_npz
from path_processing_core.npz_exporter import export_npz
from path_processing_core.polynomial_interpolator import (
    sample_global_curve,
    sample_global_curve_iter,
)
from path_processing_core.types import (
    GlobalCurveCommand,
    MCommand,
    MoveCommand,
    Position,
    ResetECommand,
    ToolChangeCommand,
)


def _pos(x: float, y: float, z: float = 0.6, a: float = 0.0, b: float = 0.0, c: float = 0.0) -> Position:
    return Position(x=x, y=y, z=z, a=a, b=b, c=c)


def _u_turn_points(
    straight_len: float = 40.0,
    radius: float = 5.0,
    arc_steps: int = 90,
    z: float = 0.6,
) -> list[Position]:
    pts = [_pos(0.0, 0.0, z), _pos(straight_len, 0.0, z)]
    cx, cy = straight_len, radius
    for i in range(1, arc_steps + 1):
        theta = -0.5 * math.pi + math.pi * (i / arc_steps)
        pts.append(_pos(cx + radius * math.cos(theta), cy + radius * math.sin(theta), z))
    pts.append(_pos(0.0, 2.0 * radius, z))
    return pts


def _bubble_turn_points(
    straight_len: float = 35.0,
    radius: float = 3.0,
    pitch: float = 4.0,
    z: float = 0.6,
) -> list[Position]:
    half_p = 0.5 * pitch
    dy_out = radius + half_p
    dx_out = math.sqrt((2.0 * radius) ** 2 - dy_out * dy_out)
    x_tan = straight_len
    x_main = x_tan + dx_out
    ang_contact = math.atan2(dy_out, dx_out)

    pts = [_pos(0.0, 0.0, z), _pos(x_tan, 0.0, z)]
    for i in range(1, 25):
        ang = 0.5 * math.pi + (ang_contact - 0.5 * math.pi) * (i / 24)
        pts.append(_pos(x_tan + radius * math.cos(ang), -radius + radius * math.sin(ang), z))
    a_start = ang_contact - math.pi
    a_end = math.pi - ang_contact
    for i in range(1, 91):
        ang = a_start + (a_end - a_start) * (i / 90)
        pts.append(_pos(x_main + radius * math.cos(ang), half_p + radius * math.sin(ang), z))
    for i in range(1, 25):
        ang = -ang_contact + (-0.5 * math.pi - (-ang_contact)) * (i / 24)
        pts.append(_pos(x_tan + radius * math.cos(ang), pitch + radius + radius * math.sin(ang), z))
    pts.append(_pos(0.0, pitch, z))
    return pts


def _polyline_curve(
    points: list[Position],
    *,
    e_per_mm: float = 1.0,
    start_e: float = 0.0,
    feedrate_mm_min: float = 600.0,
) -> GlobalCurveCommand:
    total_len = sum(
        math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
        for a, b in zip(points, points[1:])
    )
    delta_e = total_len * e_per_mm
    return GlobalCurveCommand(
        type="PRINT",
        cmd="POLYLINE",
        start_pos=points[0],
        control_points=points[1:],
        e_val=start_e + delta_e,
        delta_e=delta_e,
        feedrate=feedrate_mm_min,
        line=1,
        raw="test_fiber | fiber_source_polyline",
    )


def _moves_from_points(
    points: list[Position],
    *,
    e_per_mm: float = 1.0,
    feedrate_mm_min: float = 600.0,
    layer: int = 0,
    subtype: str = "FIBER_PRINT",
    start_e: float = 0.0,
) -> list[MoveCommand]:
    moves = []
    curr_e = start_e
    for idx, (p0, p1) in enumerate(zip(points, points[1:]), start=1):
        dist = math.dist((p0.x, p0.y, p0.z), (p1.x, p1.y, p1.z))
        de = dist * e_per_mm
        curr_e += de
        moves.append(
            MoveCommand(
                type="PRINT",
                cmd="G1",
                start_pos=p0,
                pos=p1,
                e_val=curr_e,
                delta_e=de,
                feedrate=feedrate_mm_min,
                line=idx,
                layer=layer,
                subtype=subtype,
                raw="external_npz_print_source",
            )
        )
    return moves


def test_config_validation_and_coercion():
    default_cfg = FiberCornerCompensationConfig()
    assert default_cfg.enabled is False
    assert default_cfg.is_active() is False
    assert active_fiber_corner_config(default_cfg) is None
    assert active_fiber_corner_config(None) is None

    parsed = parse_fiber_corner_config(
        {
            "enabled": True,
            "effective_half_width_mm": 0.6,
            "straight_radius_mm": 18.0,
            "corner_radius_mm": 6.0,
            "max_extrusion_scale": 1.3,
            "window_length_mm": 1.2,
            "cap_extrusion_rate": False,
        }
    )
    assert parsed is not None and parsed.is_active() is True
    assert parsed.to_dict()["effective_half_width_mm"] == pytest.approx(0.6)

    with pytest.raises(ValueError, match="corner_radius_mm"):
        FiberCornerCompensationConfig(
            enabled=True, straight_radius_mm=10.0, corner_radius_mm=12.0
        )
    with pytest.raises(ValueError, match="max_extrusion_scale"):
        FiberCornerCompensationConfig(enabled=True, max_extrusion_scale=0.95)


def test_straight_and_near_straight_stay_exact_1x():
    cfg = FiberCornerCompensationConfig(
        enabled=True,
        effective_half_width_mm=0.8,
        straight_radius_mm=15.0,
        corner_radius_mm=8.0,
        max_extrusion_scale=1.4,
        window_length_mm=1.5,
        cap_extrusion_rate=True,
    )
    straight_pts = [_pos(0.0, 0.0), _pos(1.0, 0.0), _pos(51.0, 0.0), _pos(60.0, 0.0)]
    straight_curve = _polyline_curve(straight_pts)
    base = sample_global_curve(straight_curve, dt=0.004, target_velocity=10.0)
    comp = sample_global_curve(
        straight_curve, dt=0.004, target_velocity=10.0, fiber_corner_compensation=cfg
    )
    assert len(base) == len(comp)
    np.testing.assert_allclose([p.e for p in comp], [p.e for p in base], atol=1e-9)

    gentle_pts = _u_turn_points(straight_len=20.0, radius=25.0, arc_steps=180)
    gentle_curve = _polyline_curve(gentle_pts)
    base_g = sample_global_curve(gentle_curve, dt=0.004, target_velocity=10.0)
    comp_g = sample_global_curve(
        gentle_curve, dt=0.004, target_velocity=10.0, fiber_corner_compensation=cfg
    )
    assert len(base_g) == len(comp_g)
    np.testing.assert_allclose([p.e for p in comp_g], [p.e for p in base_g], atol=1e-9)


def test_polyline_and_bspline_corners_match_outer_arc_and_cap_rate():
    radius = 5.0
    r_eff = 0.5
    cfg = FiberCornerCompensationConfig(
        enabled=True,
        effective_half_width_mm=r_eff,
        straight_radius_mm=15.0,
        corner_radius_mm=8.0,
        max_extrusion_scale=1.4,
        window_length_mm=1.5,
        cap_extrusion_rate=True,
    )
    pts = _u_turn_points(straight_len=40.0, radius=radius, arc_steps=120)
    poly_curve = _polyline_curve(pts, e_per_mm=1.0)

    base_p = sample_global_curve(poly_curve, dt=0.004, target_velocity=10.0)
    comp_p = sample_global_curve(
        poly_curve, dt=0.004, target_velocity=10.0, fiber_corner_compensation=cfg
    )
    xs = np.array([p.pos.x for p in comp_p], dtype=np.float64)
    ys = np.array([p.pos.y for p in comp_p], dtype=np.float64)
    es = np.array([p.e for p in comp_p], dtype=np.float64)
    ds = np.hypot(np.diff(xs), np.diff(ys))
    de = np.diff(es)
    mx = 0.5 * (xs[:-1] + xs[1:])
    valid = ds > 1e-5
    ratio = de[valid] / ds[valid]

    straight_mask = (mx[valid] > 5.0) & (mx[valid] < 35.0)
    arc_mask = mx[valid] > 42.0
    np.testing.assert_allclose(ratio[straight_mask], 1.0, atol=1e-6)
    np.testing.assert_allclose(ratio[arc_mask], 1.0 + r_eff / radius, atol=2e-3)
    assert float(es[-1] - base_p[-1].e) == pytest.approx(r_eff * math.pi, rel=0.04)
    assert float(np.max(de / 0.004)) <= 10.05

    # B-spline branch (SPLINE) matches same outer-arc semantics
    moves = _moves_from_points(pts, e_per_mm=1.0, subtype="CONTINUOUS_FIBER")
    gc = GlobalSplinePlanner().fit_global_curve(
        moves, corner_angle_deg=45.0, corner_retreat_ratio=0.65, density=0, degree=3
    )
    assert gc is not None and gc.cmd == "SPLINE"
    base_s = list(sample_global_curve_iter(gc, dt=0.004, target_velocity=10.0))
    comp_s = list(
        sample_global_curve_iter(
            gc, dt=0.004, target_velocity=10.0, fiber_corner_compensation=cfg
        )
    )
    assert comp_s[-1].e > base_s[-1].e + 1.0
    s_de = np.diff([p.e for p in comp_s])
    assert np.all(s_de >= -1e-12)
    assert float(np.max(s_de / 0.004)) <= 10.05


def test_bubble_turn_inflection_no_spike_and_3d_geodesic_immunity():
    pts = _bubble_turn_points(straight_len=35.0, radius=3.0, pitch=4.0)
    curve = _polyline_curve(pts, e_per_mm=1.0)
    cfg = FiberCornerCompensationConfig(
        enabled=True,
        effective_half_width_mm=1.1,
        straight_radius_mm=15.0,
        corner_radius_mm=8.0,
        max_extrusion_scale=1.25,
        window_length_mm=1.5,
        cap_extrusion_rate=True,
    )
    comp = sample_global_curve(
        curve, dt=0.004, target_velocity=10.0, fiber_corner_compensation=cfg
    )
    xs = np.array([p.pos.x for p in comp], dtype=np.float64)
    ys = np.array([p.pos.y for p in comp], dtype=np.float64)
    es = np.array([p.e for p in comp], dtype=np.float64)
    ds = np.hypot(np.diff(xs), np.diff(ys))
    de = np.diff(es)
    valid = ds > 1e-5
    ratio = de[valid] / ds[valid]
    assert float(np.min(ratio)) >= 1.0 - 1e-6
    assert float(np.max(ratio)) <= 1.25 + 1e-3
    assert float(np.max(de / 0.004)) <= 10.05

    # Pure Z sinusoidal wave with matching B tilt normals -> zero geodesic curvature
    n = 300
    zx = np.linspace(0.0, 60.0, n)
    zy = np.zeros(n)
    zz = 3.0 * np.sin(2.0 * math.pi * zx / 20.0)
    dz_dx = 3.0 * (2.0 * math.pi / 20.0) * np.cos(2.0 * math.pi * zx / 20.0)
    b_deg = np.rad2deg(np.arctan2(-dz_dx, 1.0))
    normals = kuka_abc_tool_normals(np.zeros(n), b_deg, np.zeros(n))
    z_pts = np.column_stack((zx, zy, zz))
    z_arc = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(z_pts, axis=0), axis=1))))
    kappa_g = compute_geodesic_window_curvature(z_pts, z_arc, normals, window_length_mm=1.5)
    assert float(np.max(kappa_g)) < 1e-6


def test_export_npz_local_injector_and_baseline_params_compatibility(tmp_path: Path):
    from my_project_ui.baseline_params import estimate_baseline_params_from_npz

    resin_pts = _u_turn_points(straight_len=25.0, radius=4.0, arc_steps=60, z=0.5)
    fiber_pts = _u_turn_points(straight_len=40.0, radius=5.0, arc_steps=90, z=0.6)

    def _build_commands():
        cmds = []
        line = 1
        cmds.append(
            MoveCommand(
                type="TRAVEL",
                cmd="G0",
                start_pos=_pos(-5.0, 0.0, 0.5),
                pos=resin_pts[0],
                e_val=0.0,
                delta_e=0.0,
                feedrate=600.0,
                line=line,
                layer=0,
                subtype="TRAVEL",
                raw="external_npz_start_xy_travel",
            )
        )
        line += 1
        cmds.append(ToolChangeCommand(type="TOOL_CHANGE", tool=1, line=line, layer=0, subtype="RESIN_PRINT", raw="T1"))
        line += 1
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=line, layer=0, subtype="RESIN_PRINT", raw="G92 E0", pose=resin_pts[0]))
        line += 1
        r_moves = _moves_from_points(resin_pts, e_per_mm=0.4, layer=0, subtype="RESIN_PRINT")
        for m in r_moves:
            m.line = line
            line += 1
        cmds.extend(r_moves)
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=line, layer=0, subtype="RESIN_PRINT", raw="external_npz_path_reset", pose=resin_pts[-1]))
        line += 1

        cmds.append(ToolChangeCommand(type="TOOL_CHANGE", tool=0, line=line, layer=0, subtype="FIBER_PRINT", raw="T0"))
        line += 1
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=line, layer=0, subtype="FIBER_PRINT", raw="G92 E0", pose=resin_pts[-1]))
        line += 1
        cmds.append(MoveCommand(type="TRAVEL", cmd="G0", start_pos=resin_pts[-1], pos=fiber_pts[0], e_val=0.0, delta_e=0.0, feedrate=600.0, line=line, layer=0, subtype="TRAVEL", raw="external_npz_travel"))
        line += 1
        f_moves = _moves_from_points(fiber_pts, e_per_mm=1.0, layer=0, subtype="FIBER_PRINT")
        for m in f_moves:
            m.line = line
            line += 1
        cmds.extend(f_moves)
        cmds.append(MCommand(type="M_COMMAND", code="CUT", params={"P": 1.0}, line=line, layer=0, subtype="FIBER_PRINT", raw="external_npz_cut", tool=0))
        line += 1
        cmds.append(ResetECommand(type="RESET_E", val=0.0, line=line, layer=0, subtype="FIBER_PRINT", raw="external_npz_path_reset", pose=fiber_pts[-1]))
        return cmds

    cfg = FiberCornerCompensationConfig(
        enabled=True,
        effective_half_width_mm=0.5,
        straight_radius_mm=15.0,
        corner_radius_mm=8.0,
        max_extrusion_scale=1.25,
        window_length_mm=1.5,
        cap_extrusion_rate=True,
    )
    off_base = tmp_path / "off_base.npz"
    on_base = tmp_path / "on_base.npz"
    on_injected = tmp_path / "on_injected.npz"
    common = dict(
        dt=0.004,
        default_feed_mm_s=10.0,
        enable_extrude_wait=True,
        external_npz_cut_absolute_e=True,
        cut_lift_mm=20.0,
        cut_retract_ratio=0.5,
    )
    export_npz(_build_commands(), str(off_base), **common)
    export_npz(_build_commands(), str(on_base), fiber_corner_compensation=cfg, **common)

    # Local injector applies real machine offsets and altered CUT params cleanly
    inject_npz(
        on_base,
        on_injected,
        tool_offset=(5.0, -3.0, 1.2),
        resin_z_print_compensation_mm=0.25,
        cut_lift_mm=18.0,
        cut_retract_ratio=0.4,
    )

    with (
        np.load(off_base, allow_pickle=False) as d_off,
        np.load(on_base, allow_pickle=False) as d_on,
        np.load(on_injected, allow_pickle=False) as d_inj,
    ):
        # 1. Resin rows unchanged
        r_off = d_off["tool_id"] == 2
        r_on = d_on["tool_id"] == 2
        np.testing.assert_array_equal(d_off["e"][r_off], d_on["e"][r_on])

        # 2. Fiber print E preserved exactly through local_injector
        f_on = (d_on["tool_id"] == 1) & (d_on["move_type"] == 1) & (d_on["z"] < 5.0)
        f_inj = (d_inj["tool_id"] == 1) & (d_inj["move_type"] == 1) & (d_inj["z"] < 5.0)
        np.testing.assert_allclose(d_on["e"][f_on], d_inj["e"][f_inj], atol=1e-5)
        f_off = (d_off["tool_id"] == 1) & (d_off["move_type"] == 1) & (d_off["z"] < 5.0)
        assert float(d_inj["e"][f_inj].max()) > float(d_off["e"][f_off].max()) + 1.0

        # 3. Manifest records fiber_corner_compensation
        m_on = json.loads(str(d_on["core_injection_manifest"].item()))
        assert m_on["base_parameters"]["fiber_corner_compensation"] == cfg.to_dict()

    # 4. Host baseline_params auto-estimator still recovers nominal straight cruise stats
    est = estimate_baseline_params_from_npz(str(on_injected))
    assert est is not None and est.fiber is not None
    assert est.fiber.v_nom_mm_s == pytest.approx(10.0, abs=0.05)
    assert est.fiber.rho_mm_per_mm == pytest.approx(1.0, abs=0.01)
    assert est.fiber.rate_mm_per_s == pytest.approx(10.0, abs=0.05)
