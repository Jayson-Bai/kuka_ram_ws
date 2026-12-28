"""Convert external source paths into gcode_planner parsed commands."""

from __future__ import annotations

import math

import numpy as np

from path_processing_core.bspline_approximation import GlobalSplinePlanner
from path_processing_core.polynomial_interpolator import (
    sample_global_curve_iter,
    _eval_bspline_point,
    _make_open_uniform_knots,
    _split_ctrl_components,
)
from path_processing_core.types import (
    ExtrudeWait,
    GlobalCurveCommand,
    MCommand,
    MoveCommand,
    ParsedCommandList,
    Position,
    ResetECommand,
    ToolChangeCommand,
)

from .process_params import ProcessParams
from .source_npz import MaterialPath, SourceJob


_RESIN_GCODE_TOOL = 1
_FIBER_GCODE_TOOL = 0
_EPS = 1e-9
_PRIMELINE_ORDER = -1000000
_SUPPORTED_CORE_CAPABILITIES = frozenset({"piecewise_preserve_v1"})


def source_job_to_parsed_commands(job: SourceJob, params: ProcessParams) -> ParsedCommandList:
    _validate_required_core_capabilities(job)
    travel_feed_mm_s = float(params.travel_feed_mm_s)
    if not math.isfinite(travel_feed_mm_s) or travel_feed_mm_s <= 0.0:
        raise ValueError("travel_feed_mm_s must be finite and > 0")

    commands: ParsedCommandList = []
    current_pose: Position | None = None
    current_tool: int | None = None
    current_e = 0.0
    line = 0

    line = _append_startup_head_events(commands, params, line, job)
    source_min_x, source_min_y = _job_source_xy_min(job)
    first_layer_indexes = _first_material_layer_indexes(job)

    initial_travel_added = False
    initial_print_prepare_done = False

    primeline_inserted = False

    for layer in job.layers:
        fiber_path_number = 0
        ordered_paths: list[MaterialPath] = []
        ordered_paths.extend(layer.resin_paths)
        ordered_paths.extend(layer.fiber_paths)
        if ordered_paths and not primeline_inserted:
            ordered_paths.insert(
                0,
                _make_resin_primeline_path(
                    source_min_x=source_min_x,
                    source_min_y=source_min_y,
                    params=params,
                ),
            )
            primeline_inserted = True
        for material_path in ordered_paths:
            is_primeline = _is_primeline_path(material_path)
            is_first_material_layer = (
                is_primeline
                or layer.index == first_layer_indexes.get(material_path.material)
            )
            destination_travel_feed_mm_s = _travel_feed_mm_s_for_destination(
                params, first_layer=is_first_material_layer
            )
            is_fiber = material_path.material == "F"
            tool = _tool_for_material(material_path.material)
            subtype = _subtype_for_material(material_path.material)
            first_pose = _offset_source_position(
                _position_from_row(material_path.points[0]),
                params,
                source_min_x=source_min_x,
                source_min_y=source_min_y,
            )
            if not initial_travel_added:
                line = _append_initial_start_xy_travel(
                    commands,
                    params,
                    first_pose,
                    line,
                    layer.index,
                    feed_mm_s=destination_travel_feed_mm_s,
                )
                initial_travel_added = True
                current_pose = first_pose
            if current_tool != tool:
                commands.append(
                    ToolChangeCommand(
                        type="TOOL_CHANGE",
                        tool=tool,
                        line=line,
                        layer=layer.index,
                        subtype=subtype,
                        raw=f"T{tool}",
                    )
                )
                line += 1
                commands.append(
                    ResetECommand(
                        type="RESET_E",
                        val=0.0,
                        line=line,
                        layer=layer.index,
                        subtype=subtype,
                        raw="G92 E0",
                        pose=first_pose,
                    )
                )
                line += 1
                current_tool = tool
                current_e = 0.0

            if current_pose is not None and _distance(current_pose, first_pose) > _EPS:
                commands.append(
                    MoveCommand(
                        type="TRAVEL",
                        cmd="G0",
                        start_pos=current_pose,
                        pos=first_pose,
                        e_val=current_e,
                        delta_e=0.0,
                        feedrate=destination_travel_feed_mm_s * 60.0,
                        line=line,
                        layer=layer.index,
                        subtype="TRAVEL",
                        raw="external_npz_travel",
                    )
                )
                line += 1

            e_per_mm = _e_per_mm_for_material(material_path.material, params)
            feedrate = _feed_mm_s_for_material(
                material_path.material,
                params,
                first_layer=is_first_material_layer,
            ) * 60.0
            source_positions = [
                _offset_source_position(
                    _position_from_row(row),
                    params,
                    source_min_x=source_min_x,
                    source_min_y=source_min_y,
                )
                for row in material_path.points
            ]
            if (
                not is_primeline
                and _requires_piecewise_source_e(job, material_path.material)
                and material_path.extrusion is None
            ):
                raise ValueError(
                    f"source NPZ requires piecewise_preserve_v1 E profile for "
                    f"material={material_path.material}, layer={layer.index}, "
                    f"path={material_path.order}, but layer_{layer.index:04d}_{material_path.material}_E is missing"
                )
            source_e_profile = (
                None
                if is_primeline
                else _normalize_source_e_profile(
                    material_path.extrusion,
                    len(source_positions),
                )
            )
            if source_e_profile is not None:
                source_e_scale = _source_e_scale_factor(
                    job,
                    material_path.material,
                    params,
                )
                if source_e_scale != 1.0:
                    source_e_profile = source_e_profile * source_e_scale
            previous_pose = source_positions[-1]

            if not is_fiber:
                if not initial_print_prepare_done:
                    for wait in _path_retract_waits(material_path.material, params, line, layer.index, subtype):
                        commands.append(wait)
                        current_e += wait.delta_e
                        line += 1
                    initial_print_prepare_done = True
                for wait in _path_prime_waits(
                    material_path.material,
                    params,
                    line,
                    layer.index,
                    subtype,
                ):
                    commands.append(wait)
                    current_e += wait.delta_e
                    line += 1

            print_moves, current_e = _print_moves_from_positions(
                source_positions=source_positions,
                e_start=current_e,
                e_per_mm=e_per_mm,
                source_e_profile=source_e_profile,
                feedrate=feedrate,
                line=line,
                layer=layer.index,
                subtype=subtype,
            )
            curve = _validated_spline_or_polyline(
                print_moves,
                source_positions,
                params,
                preserve_source_e=(source_e_profile is not None),
            )
            if is_primeline:
                curve.raw = "external_npz_primeline"
            curve.time_acc_s = _time_acc_s_for_material(
                material_path.material, params
            )
            curve.layer = layer.index
            curve.subtype = subtype
            commands.append(curve)
            line += 1

            if material_path.material == "F":
                commands.append(
                    MCommand(
                        type="M_COMMAND",
                        code="CUT",
                        params={"P": 1.0},
                        line=line,
                        layer=layer.index,
                        subtype=subtype,
                        raw="external_npz_cut",
                        tool=tool,
                    )
                )
                line += 1

            if material_path.material != "F":
                for wait in _path_retract_waits(material_path.material, params, line, layer.index, subtype):
                    commands.append(wait)
                    current_e += wait.delta_e
                    line += 1

            current_pose = previous_pose
            for boundary in _path_reset_commands(
                params,
                line,
                layer.index,
                subtype,
                current_pose,
            ):
                commands.append(boundary)
                line += 1
            current_e = 0.0
            if is_fiber:
                fiber_path_number += 1

    return commands


def _make_resin_primeline_path(
    *,
    source_min_x: float,
    source_min_y: float,
    params: ProcessParams,
) -> MaterialPath:
    z = float(params.resin.layer_height_mm)
    a, b, c = params.default_abc
    x = float(source_min_x) + float(params.primeline_x_mm)
    y = float(source_min_y) + float(params.primeline_y_mm)
    length = max(0.0, float(params.primeline_length_mm))
    points = np.array(
        [
            [x, y, z, a, b, c],
            [x + length, y, z, a, b, c],
        ],
        dtype=np.float64,
    )
    return MaterialPath(material="R", order=_PRIMELINE_ORDER, points=points)


def _is_primeline_path(material_path: MaterialPath) -> bool:
    return material_path.material == "R" and int(material_path.order) == _PRIMELINE_ORDER


def _process_params_for_material(material: str, params: ProcessParams):
    if material == "R":
        return params.resin
    if material == "F":
        return params.fiber
    raise ValueError(f"unknown material: {material}")


def _path_prime_waits(
    material: str,
    params: ProcessParams,
    line: int,
    layer: int,
    subtype: str,
) -> list[ExtrudeWait]:
    process = _process_params_for_material(material, params)
    prime = _make_extrude_wait(
        delta_e=float(process.prime_length_mm),
        speed_mm_s=float(process.prime_speed_mm_s),
        line=line,
        layer=layer,
        subtype=subtype,
        raw="external_npz_prime",
    )
    if prime is None:
        return []

    waits = [prime]
    settle_s = float(params.prime_settle_s)
    if settle_s > 0.0:
        waits.append(
            ExtrudeWait(
                type="EXTRUDE_WAIT",
                wait_sec=settle_s,
                delta_e=0.0,
                feedrate=prime.feedrate,
                line=line + 1,
                layer=layer,
                subtype=subtype,
                raw="external_npz_prime_settle",
            )
        )
    return waits


def _reset_boundary_commands(
    params: ProcessParams,
    line: int,
    layer: int,
    subtype: str,
    pose: Position,
    *,
    reset_raw: str,
) -> list[ResetECommand | ExtrudeWait]:
    reset = ResetECommand(
        type="RESET_E",
        val=0.0,
        line=line,
        layer=layer,
        subtype=subtype,
        raw=reset_raw,
        pose=pose,
    )
    anchor = ExtrudeWait(
        type="EXTRUDE_WAIT",
        wait_sec=float(params.dt),
        delta_e=0.0,
        feedrate=float(params.travel_feed_mm_s) * 60.0,
        line=line + 1,
        layer=layer,
        subtype=subtype,
        raw="external_npz_reset_anchor",
    )
    return [reset, anchor]


def _path_reset_commands(
    params: ProcessParams,
    line: int,
    layer: int,
    subtype: str,
    pose: Position,
) -> list[ResetECommand | ExtrudeWait]:
    return _reset_boundary_commands(
        params,
        line,
        layer,
        subtype,
        pose,
        reset_raw="external_npz_path_reset",
    )


def _path_retract_waits(
    material: str,
    params: ProcessParams,
    line: int,
    layer: int,
    subtype: str,
    *,
    raw: str = "external_npz_retract",
) -> list[ExtrudeWait]:
    process = _process_params_for_material(material, params)
    retract = _make_extrude_wait(
        delta_e=-float(process.retract_length_mm),
        speed_mm_s=float(process.retract_speed_mm_s),
        line=line,
        layer=layer,
        subtype=subtype,
        raw=raw,
    )
    return [retract] if retract is not None else []


def _make_extrude_wait(
    *,
    delta_e: float,
    speed_mm_s: float,
    line: int,
    layer: int,
    subtype: str,
    raw: str,
) -> ExtrudeWait | None:
    if abs(delta_e) <= _EPS:
        return None
    if speed_mm_s <= 0.0:
        raise ValueError("extrude wait speed must be > 0")
    return ExtrudeWait(
        type="EXTRUDE_WAIT",
        wait_sec=abs(delta_e) / speed_mm_s,
        delta_e=delta_e,
        feedrate=speed_mm_s * 60.0,
        line=line,
        layer=layer,
        subtype=subtype,
        raw=raw,
    )


def _validate_required_core_capabilities(job: SourceJob) -> None:
    """Fail-closed when a source NPZ declares offline-only Core capabilities."""
    cp = job.meta.get("core_processing")
    if not isinstance(cp, dict):
        return

    missing: list[str] = []
    required = cp.get("required_core_capabilities")
    if required is not None:
        if not isinstance(required, (list, tuple)):
            raise ValueError(
                "core_processing.required_core_capabilities must be a list of capability names"
            )
        for item in required:
            cap = str(item).strip()
            if cap and cap not in _SUPPORTED_CORE_CAPABILITIES and cap not in missing:
                missing.append(cap)

    if (
        str(cp.get("fiber_geometry_policy") or "").strip() == "preserve_polyline"
        and "fiber_preserve_polyline" not in _SUPPORTED_CORE_CAPABILITIES
        and "fiber_preserve_polyline" not in missing
    ):
        missing.append("fiber_preserve_polyline")

    if missing:
        workflow_hint = str(
            cp.get("recommended_runtime_workflow")
            or "offline_core_4ms_base_npz_then_upper_local_injector"
        )
        raise ValueError(
            "源 NPZ 要求上位机未实现的高级 Core 轨迹处理能力，已拒绝直接二次转换："
            f"missing_capabilities={missing}。"
            "请直接使用离线端 kuka_slicer 导出的 4 ms base 运行 NPZ，在上位机仅执行 "
            f"local_injector 参数注入（recommended_runtime_workflow={workflow_hint}）。"
        )


def _requires_piecewise_source_e(job: SourceJob, material: str) -> bool:
    cp = job.meta.get("core_processing")
    if not isinstance(cp, dict):
        return False

    global_mode = cp.get("source_e_profile_mode")
    legacy_policy = cp.get("extrusion_policy")
    if (
        global_mode is not None
        and legacy_policy is not None
        and str(global_mode) != str(legacy_policy)
    ):
        raise ValueError(
            "conflicting core_processing declarations: "
            f"source_e_profile_mode={global_mode!r} vs extrusion_policy={legacy_policy!r}"
        )

    by_mat_mode = cp.get("source_e_profile_mode_by_material")
    by_mat_policy = cp.get("extrusion_policy_by_material")
    mat_mode = by_mat_mode.get(material) if isinstance(by_mat_mode, dict) else None
    mat_policy = by_mat_policy.get(material) if isinstance(by_mat_policy, dict) else None
    if (
        mat_mode is not None
        and mat_policy is not None
        and str(mat_mode) != str(mat_policy)
    ):
        raise ValueError(
            f"conflicting core_processing material declarations for {material}: "
            f"{mat_mode!r} vs {mat_policy!r}"
        )

    effective_mat = mat_mode if mat_mode is not None else mat_policy
    if effective_mat is not None:
        return str(effective_mat) == "piecewise_preserve_v1"

    effective_global = global_mode if global_mode is not None else legacy_policy
    return str(effective_global) == "piecewise_preserve_v1"


def _identify_e_breakpoint_indices(moves: list[MoveCommand]) -> set[int]:
    """Return source vertex indices that bound zero-E regions or E/mm transitions."""
    n_moves = len(moves)
    if n_moves == 0:
        return set()
    pinned: set[int] = {0, n_moves}
    for idx in range(1, n_moves):
        prev_m = moves[idx - 1]
        next_m = moves[idx]
        d0 = _distance(prev_m.start_pos, prev_m.pos)
        d1 = _distance(next_m.start_pos, next_m.pos)
        de0 = float(prev_m.delta_e)
        de1 = float(next_m.delta_e)
        zero0 = abs(de0) <= 1e-12
        zero1 = abs(de1) <= 1e-12
        if zero0 != zero1:
            pinned.add(idx)
            continue
        if (not zero0) and (not zero1) and d0 > _EPS and d1 > _EPS:
            r0 = de0 / d0
            r1 = de1 / d1
            if abs(r1 - r0) > max(1e-4, 0.01 * max(abs(r0), abs(r1))):
                pinned.add(idx)
    return pinned


def _normalize_source_e_profile(
    source_e_profile: np.ndarray | None,
    point_count: int,
) -> np.ndarray | None:
    if source_e_profile is None:
        return None
    profile = np.asarray(source_e_profile, dtype=np.float64)
    if profile.ndim != 1 or profile.shape[0] != point_count:
        raise ValueError("source E profile must contain one value per source path point")
    if not np.isfinite(profile).all():
        raise ValueError("source E profile must contain only finite values")
    if profile.shape[0] > 1 and np.any(np.diff(profile) < -1e-6):
        raise ValueError("source E profile must be cumulative and non-decreasing")
    return (profile - profile[0]).astype(np.float64, copy=False)


def _source_e_scale_factor(
    job: SourceJob,
    material: str,
    params: ProcessParams,
) -> float:
    if material != "R":
        return 1.0
    if isinstance(job.meta.get("conformal_lattice_path_bridge"), dict):
        return 1.0
    if params.resin.e_per_mm_override is not None:
        override = float(params.resin.e_per_mm_override)
        if not math.isfinite(override) or override < 0.0:
            raise ValueError("resin.e_per_mm_override must be finite and >= 0")
        baseline = float(
            2.0
            * float(params.resin.layer_height_mm)
            / (math.pi * (1.75 / 2.0) ** 2)
        )
        return override / baseline
    scale = float(params.resin.extrusion_scale)
    if not math.isfinite(scale) or scale < 0.0:
        raise ValueError("resin.extrusion_scale must be finite and >= 0")
    return scale


def _resample_e_profile_along_positions(
    source_positions: list[Position],
    source_rel_e: np.ndarray,
    candidate_positions: list[Position],
) -> np.ndarray:
    """Project resampled/smoothed vertices onto source arc length to preserve local E."""
    if len(candidate_positions) <= 1 or len(source_positions) <= 1:
        return np.zeros(len(candidate_positions), dtype=np.float64)
    src_xyz = np.array([(p.x, p.y, p.z) for p in source_positions], dtype=np.float64)
    seg_vecs = np.diff(src_xyz, axis=0)
    seg_lens = np.linalg.norm(seg_vecs, axis=1)
    src_arc = np.empty(len(src_xyz), dtype=np.float64)
    src_arc[0] = 0.0
    src_arc[1:] = np.cumsum(seg_lens)
    total_src_len = float(src_arc[-1])
    if total_src_len <= _EPS:
        return np.linspace(0.0, float(source_rel_e[-1]), len(candidate_positions), dtype=np.float64)

    cand_xyz = np.array([(p.x, p.y, p.z) for p in candidate_positions], dtype=np.float64)
    cand_arc = np.empty(len(cand_xyz), dtype=np.float64)
    cand_arc[0] = 0.0
    cand_arc[-1] = total_src_len

    # Monotonic nearest-segment projection onto the source polyline.
    seg_idx = 0
    n_segs = len(seg_lens)
    for ci in range(1, len(cand_xyz) - 1):
        pt = cand_xyz[ci]
        best_d2 = float("inf")
        best_s = cand_arc[ci - 1]
        best_seg = seg_idx
        for si in range(seg_idx, n_segs):
            v = seg_vecs[si]
            l2 = float(np.dot(v, v))
            if l2 <= 1e-18:
                t = 0.0
            else:
                t = max(0.0, min(1.0, float(np.dot(pt - src_xyz[si], v)) / l2))
            proj = src_xyz[si] + t * v
            d2 = float(np.sum((pt - proj) ** 2))
            s_val = float(src_arc[si]) + t * float(seg_lens[si])
            if s_val < cand_arc[ci - 1] - 1e-9:
                continue
            if d2 < best_d2 - 1e-18:
                best_d2 = d2
                best_s = s_val
                best_seg = si
            elif si > best_seg + 8 and d2 > best_d2 * 4.0 + 1.0:
                break
        cand_arc[ci] = max(cand_arc[ci - 1], min(total_src_len, best_s))
        seg_idx = best_seg

    resampled = np.interp(cand_arc, src_arc, source_rel_e)
    resampled[0] = 0.0
    resampled[-1] = float(source_rel_e[-1])
    return np.maximum.accumulate(resampled)


def _print_moves_from_positions(
    *,
    source_positions: list[Position],
    e_start: float,
    e_per_mm: float,
    feedrate: float,
    line: int,
    layer: int,
    subtype: str,
    source_e_profile: np.ndarray | None = None,
) -> tuple[list[MoveCommand], float]:
    if source_e_profile is not None:
        source_e_profile = _normalize_source_e_profile(
            source_e_profile,
            len(source_positions),
        )
    moves: list[MoveCommand] = []
    current_e = e_start
    previous = source_positions[0]
    for offset, next_pos in enumerate(source_positions[1:]):
        if source_e_profile is None:
            delta_e = _distance(previous, next_pos) * e_per_mm
            current_e += delta_e
        else:
            target_e = e_start + float(source_e_profile[offset + 1])
            delta_e = target_e - current_e
            current_e = target_e
        moves.append(
            MoveCommand(
                type="PRINT",
                cmd="G1",
                start_pos=previous,
                pos=next_pos,
                e_val=current_e,
                delta_e=delta_e,
                feedrate=feedrate,
                line=line + offset,
                layer=layer,
                subtype=subtype,
                raw="external_npz_print_source",
            )
        )
        previous = next_pos
    return moves, current_e


def _validated_spline_or_polyline(
    moves: list[MoveCommand],
    source_positions: list[Position],
    params: ProcessParams,
    *,
    preserve_source_e: bool = False,
) -> GlobalCurveCommand:
    if not moves:
        return GlobalCurveCommand(
            type="PRINT",
            cmd="POLYLINE",
            start_pos=source_positions[0],
            control_points=[],
            e_val=0.0,
            delta_e=0.0,
            feedrate=0.0,
            line=0,
            raw="external_npz_empty_polyline",
            original_moves=[],
        )

    pinned_indices = _identify_e_breakpoint_indices(moves) if preserve_source_e else None
    smoothed_positions = _prepare_external_smoothing_positions(
        source_positions,
        params,
        pinned_indices=pinned_indices,
    )
    raw = (
        "external_npz_smoothed_polyline"
        if _positions_changed(source_positions, smoothed_positions)
        else "external_npz_polyline"
    )
    candidate_positions = smoothed_positions
    candidate_max_angle = _sampled_polyline_max_turn_angle_deg(
        candidate_positions, moves, params
    )
    angle_threshold = max(0.0, float(params.corner_angle_deg))
    if candidate_max_angle > angle_threshold:
        repaired_positions = _rdp_fillet_positions(
            source_positions,
            params,
            pinned_indices=pinned_indices,
        )
        if _positions_changed(source_positions, repaired_positions):
            repaired_max_angle = _sampled_polyline_max_turn_angle_deg(
                repaired_positions, moves, params
            )
            if repaired_max_angle <= candidate_max_angle:
                candidate_positions = repaired_positions
                raw = "external_npz_curvature_smoothed_polyline"

    if not _positions_changed(source_positions, candidate_positions):
        return _make_polyline_curve(
            moves,
            raw="external_npz_polyline",
            preserve_e_profile=preserve_source_e,
        )

    e_start = moves[0].e_val - moves[0].delta_e
    resampled_e = None
    if preserve_source_e:
        src_rel_e = np.array(
            [0.0] + [m.e_val - e_start for m in moves],
            dtype=np.float64,
        )
        resampled_e = _resample_e_profile_along_positions(
            source_positions,
            src_rel_e,
            candidate_positions,
        )
    smoothed_moves, _ = _print_moves_from_positions(
        source_positions=candidate_positions,
        e_start=e_start,
        e_per_mm=_e_per_mm_from_moves(moves),
        source_e_profile=resampled_e,
        feedrate=moves[0].feedrate,
        line=moves[0].line,
        layer=moves[0].layer,
        subtype=moves[0].subtype,
    )
    return _make_polyline_curve(
        smoothed_moves,
        raw=raw,
        preserve_e_profile=preserve_source_e,
    )


def _sampled_polyline_max_turn_angle_deg(
    positions: list[Position],
    moves: list[MoveCommand],
    params: ProcessParams,
) -> float:
    if len(positions) < 3 or not moves:
        return 0.0
    probe_moves, _ = _print_moves_from_positions(
        source_positions=positions,
        e_start=moves[0].e_val - moves[0].delta_e,
        e_per_mm=_e_per_mm_from_moves(moves),
        feedrate=moves[0].feedrate,
        line=moves[0].line,
        layer=moves[0].layer,
        subtype=moves[0].subtype,
    )
    curve = _make_polyline_curve(probe_moves, raw="external_npz_probe_polyline")
    sampled_points = [
        sample.pos
        for sample in sample_global_curve_iter(
            curve,
            dt=max(_EPS, float(params.dt)),
            target_velocity=max(_EPS, float(moves[0].feedrate) / 60.0),
        )
    ]
    return _polyline_max_turn_angle_deg(sampled_points, min_segment_mm=0.02)


def _rdp_fillet_positions(
    positions: list[Position],
    params: ProcessParams,
    *,
    pinned_indices: set[int] | None = None,
) -> list[Position]:
    if len(positions) < 3:
        return positions
    epsilon = max(0.03, min(0.2, float(params.corner_retreat_max_mm) * 0.375))
    simplified = _rdp_simplify_positions(
        positions,
        epsilon,
        pinned_indices=pinned_indices,
    )
    if len(simplified) < 3:
        return positions
    return _blend_sharp_corners(
        simplified,
        angle_threshold_deg=max(0.0, float(params.corner_angle_deg)),
        retreat_ratio=max(0.0, min(1.0, float(params.corner_retreat_ratio))),
        retreat_max_mm=max(0.0, float(params.corner_retreat_max_mm)),
        blend_segments=max(2, int(params.corner_blend_segments)),
    )


def _rdp_simplify_positions(
    points: list[Position],
    epsilon: float,
    *,
    pinned_indices: set[int] | None = None,
    _offset: int = 0,
) -> list[Position]:
    if len(points) <= 2 or epsilon <= _EPS:
        return points
    if pinned_indices:
        interior_pinned = [
            idx
            for idx in range(1, len(points) - 1)
            if (_offset + idx) in pinned_indices
        ]
        if interior_pinned:
            split_index = interior_pinned[len(interior_pinned) // 2]
            left = _rdp_simplify_positions(
                points[: split_index + 1],
                epsilon,
                pinned_indices=pinned_indices,
                _offset=_offset,
            )
            right = _rdp_simplify_positions(
                points[split_index:],
                epsilon,
                pinned_indices=pinned_indices,
                _offset=_offset + split_index,
            )
            return left[:-1] + right
    max_distance = -1.0
    split_index = -1
    for index, point in enumerate(points[1:-1], start=1):
        distance = _point_to_segment_distance(point, points[0], points[-1])
        if distance > max_distance:
            max_distance = distance
            split_index = index
    if max_distance > epsilon and split_index > 0:
        left = _rdp_simplify_positions(
            points[: split_index + 1],
            epsilon,
            pinned_indices=pinned_indices,
            _offset=_offset,
        )
        right = _rdp_simplify_positions(
            points[split_index:],
            epsilon,
            pinned_indices=pinned_indices,
            _offset=_offset + split_index,
        )
        return left[:-1] + right
    return [points[0], points[-1]]


def _fit_validated_spline(
    moves: list[MoveCommand],
    source_positions: list[Position],
    params: ProcessParams,
) -> GlobalCurveCommand | None:
    curve = GlobalSplinePlanner().fit_global_curve(
        moves,
        corner_angle_deg=float(params.corner_angle_deg),
        corner_retreat_ratio=float(params.corner_retreat_ratio),
        density=max(0, int(params.density)),
        degree=max(1, int(params.degree)),
        max_fit_points=max(2, int(params.max_fit_points_per_segment)),
    )
    if curve is None or (curve.cmd or "").upper() != "SPLINE":
        return None

    max_error = max(0.0, float(params.spline_max_error_mm))
    max_angle = max(0.0, float(params.spline_max_angle_deg))
    if _curve_max_bidirectional_error_mm(curve, source_positions) > max_error:
        return None
    if _curve_max_turn_angle_deg(
        curve,
        source_positions,
        min_segment_mm=max(_EPS, float(params.source_merge_distance_mm)),
    ) > max_angle:
        return None

    curve.type = "PRINT"
    curve.raw = "external_npz_validated_bspline"
    curve.original_moves = list(moves)
    return curve


def _make_polyline_curve(
    moves: list[MoveCommand],
    raw: str,
    *,
    preserve_e_profile: bool = False,
) -> GlobalCurveCommand:
    first = moves[0]
    last = moves[-1]
    start_e = first.e_val - first.delta_e
    e_profile = (
        [float(start_e)] + [float(move.e_val) for move in moves]
        if preserve_e_profile
        else None
    )
    return GlobalCurveCommand(
        type="PRINT",
        cmd="POLYLINE",
        start_pos=first.start_pos,
        control_points=[move.pos for move in moves],
        e_val=last.e_val,
        delta_e=sum(move.delta_e for move in moves),
        feedrate=first.feedrate,
        line=first.line,
        raw=raw,
        original_moves=list(moves),
        e_profile=e_profile,
    )


def _curve_max_bidirectional_error_mm(
    curve: GlobalCurveCommand,
    source_positions: list[Position],
) -> float:
    curve_points = _sample_spline_positions(curve, source_positions)
    if len(curve_points) < 2 or len(source_positions) < 2:
        return 0.0

    max_curve_to_source = max(
        _point_to_polyline_distance(point, source_positions)
        for point in curve_points
    )
    max_source_to_curve = max(
        _point_to_polyline_distance(point, curve_points)
        for point in source_positions
    )
    return max(max_curve_to_source, max_source_to_curve)


def _curve_max_turn_angle_deg(
    curve: GlobalCurveCommand,
    source_positions: list[Position],
    *,
    min_segment_mm: float,
) -> float:
    points = _sample_spline_positions(
        curve,
        source_positions,
        sample_count=max(128, min(1000, len(source_positions) * 4)),
    )
    return _polyline_max_turn_angle_deg(points, min_segment_mm=min_segment_mm)


def _prepare_external_smoothing_positions(
    positions: list[Position],
    params: ProcessParams,
    *,
    pinned_indices: set[int] | None = None,
) -> list[Position]:
    if len(positions) < 3:
        return positions
    angle_threshold = max(0.0, float(params.corner_angle_deg))
    merge_distance = max(0.0, float(params.source_merge_distance_mm))
    if _polyline_max_turn_angle_deg(
        positions, min_segment_mm=max(_EPS, min(merge_distance, 0.02))
    ) < angle_threshold:
        return positions
    merged = _merge_short_source_segments(
        positions,
        min_distance=merge_distance,
        pinned_indices=pinned_indices,
    )
    if len(merged) < 3:
        return merged
    return _blend_sharp_corners(
        merged,
        angle_threshold_deg=angle_threshold,
        retreat_ratio=max(0.0, min(1.0, float(params.corner_retreat_ratio))),
        retreat_max_mm=max(0.0, float(params.corner_retreat_max_mm)),
        blend_segments=max(2, int(params.corner_blend_segments)),
    )


def _merge_short_source_segments(
    positions: list[Position],
    *,
    min_distance: float,
    pinned_indices: set[int] | None = None,
) -> list[Position]:
    if len(positions) <= 2 or min_distance <= _EPS:
        return positions
    pinned = pinned_indices or set()
    merged = [positions[0]]
    for idx, point in enumerate(positions[1:-1], start=1):
        if idx in pinned or _distance(merged[-1], point) >= min_distance:
            merged.append(point)
    if _distance(merged[-1], positions[-1]) > _EPS or len(merged) == 1:
        merged.append(positions[-1])
    else:
        merged[-1] = positions[-1]
    return merged


def _blend_sharp_corners(
    positions: list[Position],
    *,
    angle_threshold_deg: float,
    retreat_ratio: float,
    retreat_max_mm: float,
    blend_segments: int,
) -> list[Position]:
    retreats = [0.0] * len(positions)
    min_fillet_radius = max(0.08, min(0.2, retreat_max_mm * 0.2))
    nominal_retreat_max = retreat_max_mm * 0.5 if retreat_max_mm > _EPS else float("inf")

    for index in range(1, len(positions) - 1):
        prev_pos = positions[index - 1]
        corner = positions[index]
        next_pos = positions[index + 1]
        in_len = _distance(prev_pos, corner)
        out_len = _distance(corner, next_pos)
        turn_angle = _turn_angle_deg(prev_pos, corner, next_pos)
        if (
            in_len > _EPS
            and out_len > _EPS
            and turn_angle >= angle_threshold_deg
            and retreat_ratio > _EPS
        ):
            shape_limit = min(in_len, out_len) * retreat_ratio
            half_angle = math.radians(min(179.0, max(0.0, turn_angle))) * 0.5
            radius_retreat = min_fillet_radius * math.tan(half_angle)
            preferred_retreat = min(shape_limit, nominal_retreat_max)
            retreats[index] = min(shape_limit, max(preferred_retreat, radius_retreat))

    for seg_index, (start, end) in enumerate(zip(positions, positions[1:])):
        seg_len = _distance(start, end)
        if seg_len <= _EPS:
            continue
        left = retreats[seg_index] if 0 < seg_index < len(positions) - 1 else 0.0
        right_index = seg_index + 1
        right = retreats[right_index] if 0 < right_index < len(positions) - 1 else 0.0
        total = left + right
        limit = seg_len * 0.9
        if total > limit and total > _EPS:
            scale = limit / total
            if left > 0.0:
                retreats[seg_index] *= scale
            if right > 0.0:
                retreats[right_index] *= scale

    out = [positions[0]]
    arc_step_deg = max(5.0, min(30.0, 90.0 / max(2, blend_segments)))
    for index in range(1, len(positions) - 1):
        prev_pos = positions[index - 1]
        corner = positions[index]
        next_pos = positions[index + 1]
        retreat = retreats[index]
        if retreat <= _EPS:
            _append_distinct_position(out, corner)
            continue

        in_len = _distance(prev_pos, corner)
        out_len = _distance(corner, next_pos)
        entry = _position_along(corner, prev_pos, retreat / in_len)
        exit_pos = _position_along(corner, next_pos, retreat / out_len)
        _append_distinct_position(out, entry)
        if not _append_circular_fillet_positions(
            out,
            entry,
            corner,
            exit_pos,
            prev_pos,
            next_pos,
            step_angle_deg=arc_step_deg,
        ):
            _append_midpoint_fillet_positions(out, entry, corner, exit_pos, blend_segments)
        _append_distinct_position(out, exit_pos)

    _append_distinct_position(out, positions[-1])
    return out


def _append_circular_fillet_positions(
    out: list[Position],
    entry: Position,
    corner: Position,
    exit_pos: Position,
    prev_pos: Position,
    next_pos: Position,
    *,
    step_angle_deg: float,
) -> bool:
    in_dx = corner.x - prev_pos.x
    in_dy = corner.y - prev_pos.y
    out_dx = next_pos.x - corner.x
    out_dy = next_pos.y - corner.y
    in_len = math.hypot(in_dx, in_dy)
    out_len = math.hypot(out_dx, out_dy)
    if in_len <= _EPS or out_len <= _EPS:
        return False

    ux = in_dx / in_len
    uy = in_dy / in_len
    vx = out_dx / out_len
    vy = out_dy / out_len
    n1x = -uy
    n1y = ux
    n2x = -vy
    n2y = vx
    rhs_x = exit_pos.x - entry.x
    rhs_y = exit_pos.y - entry.y
    det = n2x * n1y - n1x * n2y
    if abs(det) <= _EPS:
        return False

    scale = (rhs_x * (-n2y) - (-n2x) * rhs_y) / det
    center_x = entry.x + scale * n1x
    center_y = entry.y + scale * n1y
    radius = math.hypot(entry.x - center_x, entry.y - center_y)
    if radius <= _EPS:
        return False

    start_angle = math.atan2(entry.y - center_y, entry.x - center_x)
    end_angle = math.atan2(exit_pos.y - center_y, exit_pos.x - center_x)
    cross = ux * vy - uy * vx
    if cross > 0.0:
        while end_angle < start_angle:
            end_angle += 2.0 * math.pi
    else:
        while end_angle > start_angle:
            end_angle -= 2.0 * math.pi

    sweep = end_angle - start_angle
    if abs(sweep) <= _EPS:
        return False
    segment_count = max(2, int(math.ceil(abs(math.degrees(sweep)) / step_angle_deg)))
    for step in range(1, segment_count):
        t = step / segment_count
        angle = start_angle + sweep * t
        _append_distinct_position(
            out,
            Position(
                x=center_x + radius * math.cos(angle),
                y=center_y + radius * math.sin(angle),
                z=entry.z + (exit_pos.z - entry.z) * t,
                a=entry.a + (exit_pos.a - entry.a) * t,
                b=entry.b + (exit_pos.b - entry.b) * t,
                c=entry.c + (exit_pos.c - entry.c) * t,
            ),
        )
    return True


def _append_midpoint_fillet_positions(
    out: list[Position],
    entry: Position,
    corner: Position,
    exit_pos: Position,
    blend_segments: int,
) -> None:
    control1 = _position_along(entry, corner, 0.25)
    control2 = _position_along(exit_pos, corner, 0.25)
    for step in range(1, max(2, blend_segments)):
        t = step / max(2, blend_segments)
        _append_distinct_position(out, _cubic_position(entry, control1, control2, exit_pos, t))


def _polyline_max_turn_angle_deg(points: list[Position], *, min_segment_mm: float) -> float:
    max_angle = 0.0
    for prev_pos, corner, next_pos in zip(points, points[1:], points[2:]):
        if (
            _distance(prev_pos, corner) < min_segment_mm
            or _distance(corner, next_pos) < min_segment_mm
        ):
            continue
        max_angle = max(max_angle, _turn_angle_deg(prev_pos, corner, next_pos))
    return max_angle


def _turn_angle_deg(prev_pos: Position, corner: Position, next_pos: Position) -> float:
    ax = corner.x - prev_pos.x
    ay = corner.y - prev_pos.y
    az = corner.z - prev_pos.z
    bx = next_pos.x - corner.x
    by = next_pos.y - corner.y
    bz = next_pos.z - corner.z
    a_len = math.sqrt(ax * ax + ay * ay + az * az)
    b_len = math.sqrt(bx * bx + by * by + bz * bz)
    if a_len <= _EPS or b_len <= _EPS:
        return 0.0
    dot = max(-1.0, min(1.0, (ax * bx + ay * by + az * bz) / (a_len * b_len)))
    return math.degrees(math.acos(dot))


def _position_along(start: Position, end: Position, ratio: float) -> Position:
    return Position(
        x=start.x + (end.x - start.x) * ratio,
        y=start.y + (end.y - start.y) * ratio,
        z=start.z + (end.z - start.z) * ratio,
        a=start.a + (end.a - start.a) * ratio,
        b=start.b + (end.b - start.b) * ratio,
        c=start.c + (end.c - start.c) * ratio,
    )


def _cubic_position(
    start: Position,
    control1: Position,
    control2: Position,
    end: Position,
    t: float,
) -> Position:
    omt = 1.0 - t
    b0 = omt * omt * omt
    b1 = 3.0 * omt * omt * t
    b2 = 3.0 * omt * t * t
    b3 = t * t * t
    return Position(
        x=b0 * start.x + b1 * control1.x + b2 * control2.x + b3 * end.x,
        y=b0 * start.y + b1 * control1.y + b2 * control2.y + b3 * end.y,
        z=b0 * start.z + b1 * control1.z + b2 * control2.z + b3 * end.z,
        a=b0 * start.a + b1 * control1.a + b2 * control2.a + b3 * end.a,
        b=b0 * start.b + b1 * control1.b + b2 * control2.b + b3 * end.b,
        c=b0 * start.c + b1 * control1.c + b2 * control2.c + b3 * end.c,
    )


def _append_distinct_position(points: list[Position], point: Position) -> None:
    if not points or _distance(points[-1], point) > _EPS:
        points.append(point)


def _positions_changed(before: list[Position], after: list[Position]) -> bool:
    if len(before) != len(after):
        return True
    return any(_distance(left, right) > _EPS for left, right in zip(before, after))


def _e_per_mm_from_moves(moves: list[MoveCommand]) -> float:
    for move in moves:
        length = _distance(move.start_pos, move.pos)
        if length > _EPS:
            return move.delta_e / length
    return 0.0


def _sample_spline_positions(
    curve: GlobalCurveCommand,
    source_positions: list[Position],
    sample_count: int | None = None,
) -> list[Position]:
    ctrl = [curve.start_pos] + list(curve.control_points)
    degree = min(3, len(ctrl) - 1)
    if len(ctrl) < 2 or degree < 1:
        return ctrl

    if sample_count is None:
        sample_count = max(64, min(800, len(source_positions) * 2))
    knots = _make_open_uniform_knots(len(ctrl), degree)
    u_min = knots[degree]
    u_max = knots[len(ctrl)]
    ctrl_xyzabc = _split_ctrl_components(ctrl)
    span = degree
    samples: list[Position] = []
    for idx in range(sample_count + 1):
        u = u_min + (u_max - u_min) * idx / sample_count
        point, span = _eval_bspline_point(u, degree, knots, ctrl_xyzabc, len(ctrl), span)
        samples.append(point)
    return samples


def _point_to_polyline_distance(point: Position, polyline: list[Position]) -> float:
    if len(polyline) == 1:
        return _distance(point, polyline[0])
    return min(
        _point_to_segment_distance(point, start, end)
        for start, end in zip(polyline, polyline[1:])
    )


def _point_to_segment_distance(point: Position, start: Position, end: Position) -> float:
    vx = end.x - start.x
    vy = end.y - start.y
    vz = end.z - start.z
    wx = point.x - start.x
    wy = point.y - start.y
    wz = point.z - start.z
    denom = vx * vx + vy * vy + vz * vz
    if denom <= _EPS:
        return _distance(point, start)
    t = max(0.0, min(1.0, (wx * vx + wy * vy + wz * vz) / denom))
    projection = Position(
        x=start.x + vx * t,
        y=start.y + vy * t,
        z=start.z + vz * t,
        a=0.0,
        b=0.0,
        c=0.0,
    )
    return _distance(point, projection)


def _polyline_length(points: list[Position]) -> float:
    return sum(_distance(start, end) for start, end in zip(points, points[1:]))


def _job_source_xy_min(job: SourceJob) -> tuple[float, float]:
    min_x: float | None = None
    min_y: float | None = None
    for layer in job.layers:
        for material_path in [*layer.resin_paths, *layer.fiber_paths]:
            points = np.asarray(material_path.points, dtype=np.float64)
            if points.size == 0:
                continue
            path_min_x = float(np.min(points[:, 0]))
            path_min_y = float(np.min(points[:, 1]))
            min_x = path_min_x if min_x is None else min(min_x, path_min_x)
            min_y = path_min_y if min_y is None else min(min_y, path_min_y)
    return (0.0 if min_x is None else min_x, 0.0 if min_y is None else min_y)


def _offset_source_position(
    position: Position,
    params: ProcessParams,
    *,
    source_min_x: float,
    source_min_y: float,
) -> Position:
    return Position(
        x=position.x - source_min_x + float(params.start_x_mm),
        y=position.y - source_min_y + float(params.start_y_mm),
        z=position.z,
        a=position.a,
        b=position.b,
        c=position.c,
    )


def _append_initial_start_xy_travel(
    commands: ParsedCommandList,
    params: ProcessParams,
    first_pose: Position,
    line: int,
    layer: int,
    *,
    feed_mm_s: float,
) -> int:
    start_pose = Position(
        x=0.0,
        y=0.0,
        z=0.0,
        a=float(params.default_a),
        b=float(params.default_b),
        c=float(params.default_c),
    )
    if _distance(start_pose, first_pose) <= _EPS:
        return line
    commands.append(
        MoveCommand(
            type="TRAVEL",
            cmd="G0",
            start_pos=start_pose,
            pos=first_pose,
            e_val=0.0,
            delta_e=0.0,
            feedrate=float(feed_mm_s) * 60.0,
            line=line,
            layer=layer,
            subtype="TRAVEL",
            raw="external_npz_start_xy_travel",
        )
    )
    return line + 1


def _position_from_row(row: np.ndarray) -> Position:
    return Position(
        x=float(row[0]),
        y=float(row[1]),
        z=float(row[2]),
        a=float(row[3]),
        b=float(row[4]),
        c=float(row[5]),
    )


def _distance(a: Position, b: Position) -> float:
    return math.sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2)


def _tool_for_material(material: str) -> int:
    if material == "R":
        return _RESIN_GCODE_TOOL
    if material == "F":
        return _FIBER_GCODE_TOOL
    raise ValueError(f"unknown material: {material}")


def _subtype_for_material(material: str) -> str:
    if material == "R":
        return "RESIN_PRINT"
    if material == "F":
        return "FIBER_PRINT"
    raise ValueError(f"unknown material: {material}")


def _time_acc_s_for_material(material: str, params: ProcessParams) -> float | None:
    if material == "F":
        value = float(params.fiber.start_accel_s)
        return value if value > 0.0 else None
    if material == "R":
        return None
    raise ValueError(f"unknown material: {material}")


def _e_per_mm_for_material(material: str, params: ProcessParams) -> float:
    if material == "R":
        return params.resin.e_per_mm()
    if material == "F":
        return params.fiber.e_per_mm()
    raise ValueError(f"unknown material: {material}")


def _feed_mm_s_for_material(
    material: str,
    params: ProcessParams,
    *,
    first_layer: bool,
) -> float:
    process = _process_params_for_material(material, params)
    if first_layer:
        return float(process.first_layer_feed_mm_s)
    return float(process.feed_mm_s)


def _travel_feed_mm_s_for_destination(
    params: ProcessParams,
    *,
    first_layer: bool,
) -> float:
    if first_layer:
        return float(params.first_layer_travel_feed_mm_s)
    return float(params.travel_feed_mm_s)


def _first_material_layer_indexes(job: SourceJob) -> dict[str, int]:
    indexes: dict[str, int] = {}
    for layer in job.layers:
        if layer.resin_paths and "R" not in indexes:
            indexes["R"] = layer.index
        if layer.fiber_paths and "F" not in indexes:
            indexes["F"] = layer.index
    return indexes


def _job_materials(job: SourceJob) -> set[str]:
    materials: set[str] = set()
    for layer in job.layers:
        if layer.resin_paths:
            materials.add("R")
        if layer.fiber_paths:
            materials.add("F")
    return materials


def _append_startup_head_events(
    commands: ParsedCommandList,
    params: ProcessParams,
    line: int,
    job: SourceJob,
) -> int:
    active_materials = _job_materials(job)
    for material, code in (("R", "M106"), ("F", "M106"), ("R", "M104"), ("F", "M104")):
        if material not in active_materials:
            continue
        process = params.resin if material == "R" else params.fiber
        gcode_tool = _tool_for_material(material)
        subtype = _subtype_for_material(material)
        if code == "M104":
            if process.temperature_c <= 0:
                continue
            commands.append(
                MCommand(
                    type="M_COMMAND",
                    code="M104",
                    params={"S": float(process.temperature_c), "T": float(gcode_tool)},
                    line=line,
                    layer=0,
                    subtype=subtype,
                    raw=f"M104 T{gcode_tool} S{process.temperature_c}",
                    tool=gcode_tool,
                )
            )
        else:
            commands.append(
                MCommand(
                    type="M_COMMAND",
                    code="M106" if process.fan_enabled else "M107",
                    params={"T": float(gcode_tool)},
                    line=line,
                    layer=0,
                    subtype=subtype,
                    raw=("M106" if process.fan_enabled else "M107") + f" T{gcode_tool}",
                    tool=gcode_tool,
                )
            )
        line += 1
    return line
