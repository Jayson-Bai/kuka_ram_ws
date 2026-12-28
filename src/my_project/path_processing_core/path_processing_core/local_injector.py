"""Minimal local Core NPZ injector.

Only marked synthetic blocks are rebuilt. Ordinary print trajectories, E values,
path order and reset/event payloads are preserved. Synthetic segments use the
same Core sampler as the full exporter; malformed or ambiguous blocks fail
closed instead of producing a best-effort trajectory.
"""
from __future__ import annotations

from .cut_sync import cut_sync_payload, sync_payload

from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import re
import tempfile
from typing import Any

import numpy as np

from . import npz_workspace as _storage
from .polynomial_interpolator import sample_global_curve_iter
from .types import GlobalCurveCommand, Position
from .resin_wipe import RESIN_WIPE_MM, RESIN_WIPE_POLICY, wipe_target_y
from .resin_extrusion import BOUNDARY_FORMAT, BOUNDARY_PARAMS

_PART_RE = re.compile(r"^(?P<base>.+)_part(?P<part>\d{4})$")

# Firmware CUT physical sequence duration (seconds), matching
# cutter_run_cut_sequence: K1 descent 7.0, MOS pulse1 1.0,
# rebound 0.3, MOS pulse2 1.0, K2 rise ~2.0.
_CUT_FIRMWARE_TIME_S = 11.3
_MAX_ESTIMATED_ROWS = 4_000_000
_TIMING_PRINT = 0
_TIMING_TRAVEL = 1
_TIMING_WAIT = 2
_TIMING_CUT = 3
_TIMING_EVENT = 4
_HIGH_PRECISION_MAP = {
    "x": "x64",
    "y": "y64",
    "z": "z64",
    "a": "a64",
    "b": "b64",
    "c": "c64",
    "e": "e64",
}
_HIGH_PRECISION_FIELDS = tuple(_HIGH_PRECISION_MAP.values())
_HIGH_PRECISION_POSE_FIELDS = _HIGH_PRECISION_FIELDS[:6]
_INJECTION_FORMAT_V1 = "core_npz_local_injection_v1"
_INJECTION_FORMAT_V2 = "core_npz_local_injection_v2"
_OFFSET_KIND = "command_compensation"
_OFFSET_FRAME = "calibrated_flat_print_reference"
_ABC_CONVENTION = "KUKA_AZ_BY_CX"
_ABC_SEMANTICS = "relative_to_calibrated_flat_printing_pose"
_OFFSET_APPLICATION = "per_sample_pose_rotated"

_REQUIRED = {
    "seq", "x", "y", "z", "a", "b", "c", "e", "tool_id", "move_type",
    "event_flag", "event_type", "payload", "trigger_seq", "layer_index",
    "preview_layer_index", "path_id", "path_end_flag", "planned_time_s",
    "core_injection_manifest", "core_injection_block_id", "core_injection_role",
    "core_injection_role_vocab_keys", "core_injection_role_vocab_vals",
    "move_type_vocab_keys", "move_type_vocab_vals",
    "event_type_vocab_keys", "event_type_vocab_vals",
}


@dataclass(frozen=True)
class LocalInjectionParams:
    tool_offset: tuple[float, float, float] | None = None
    resin_z_print_compensation_mm: float | None = None
    tool_change_safe_lift_mm: float | None = None
    cut_lift_mm: float | None = None
    cut_retract_ratio: float | None = None
    cut_retract_delay_s: float | None = None
    cut_travel_delay_s: float | None = None
    resin_layer_end_retract_mm: float | None = None
    resin_layer_start_prime_mm: float | None = None

    def as_overrides(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if self.tool_offset is not None:
            if len(self.tool_offset) != 3:
                raise ValueError("tool_offset must contain exactly 3 values")
            values = tuple(float(v) for v in self.tool_offset)
            if not all(math.isfinite(v) for v in values):
                raise ValueError("tool_offset must be finite")
            out["tool_offset"] = list(values)
        for name in (
            "resin_z_print_compensation_mm", "tool_change_safe_lift_mm",
            "cut_lift_mm", "cut_retract_ratio",
            "cut_retract_delay_s", "cut_travel_delay_s",
            "resin_layer_end_retract_mm", "resin_layer_start_prime_mm",
        ):
            value = getattr(self, name)
            if value is not None:
                value = float(value)
                if not math.isfinite(value):
                    raise ValueError(f"{name} must be finite")
                if name in (
                    "tool_change_safe_lift_mm", "cut_lift_mm", "cut_retract_ratio",
                    "cut_retract_delay_s", "cut_travel_delay_s", *BOUNDARY_PARAMS,
                ) and value < 0:
                    raise ValueError(f"{name} must be >= 0")
                out[name] = value
        return out


def _part_sort_key(path: Path) -> int:
    match = _PART_RE.match(path.stem)
    return int(match.group("part")) if match else -1


def _part_files(path: Path) -> list[Path]:
    if path.is_dir():
        files = list(path.glob("*.npz"))
    elif not path.exists():
        files = list(path.parent.glob(f"{path.stem}_part*.npz"))
    else:
        match = _PART_RE.match(path.stem)
        files = (
            list(path.parent.glob(f"{match.group('base')}_part*.npz"))
            if match else [path]
        )
    files.sort(key=lambda p: (_part_sort_key(p), p.name))
    if not files:
        raise ValueError("no NPZ parts found")
    return files


def _read_parts(
    files: list[Path],
    workspace=None,
) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray], list[str]]:
    chunks: list[dict[str, np.ndarray]] = []
    for path in files:
        if workspace is not None:
            chunks.append(workspace.read(path))
        else:
            with np.load(path, allow_pickle=False) as data:
                chunks.append({key: data[key].copy() for key in data.files})
    first_keys = set(chunks[0])
    missing = sorted(_REQUIRED - first_keys)
    if missing:
        raise ValueError(
            "NPZ is not a core_npz_local_injection_v1 file; missing fields: "
            + ", ".join(missing)
        )
    n = len(chunks[0]["seq"])
    row_keys = [key for key, value in chunks[0].items() if value.ndim == 1 and len(value) == n]
    for part_index, chunk in enumerate(chunks):
        if set(chunk) != first_keys:
            raise ValueError(f"NPZ part {part_index} schema differs from the first part")
        part_n = len(chunk["seq"])
        for key in row_keys:
            if chunk[key].ndim != 1 or len(chunk[key]) != part_n:
                raise ValueError(f"NPZ part {part_index} field length mismatch: {key}")
    static = {key: value for key, value in chunks[0].items() if key not in row_keys}
    for part_index, chunk in enumerate(chunks[1:], start=1):
        for key, value in static.items():
            if not np.array_equal(value, chunk[key]):
                raise ValueError(f"NPZ part {part_index} static field differs: {key}")
    if workspace is None:
        arrays = {key: np.concatenate([chunk[key] for chunk in chunks]) for key in row_keys}
    else:
        static = {key: value.copy() for key, value in static.items()}
        arrays = _storage.DiskArrays(workspace)
        for key in row_keys:
            if len(chunks) == 1 and chunks[0][key].dtype == _storage.concatenated_dtype([chunks[0][key]]):
                arrays.put(key, chunks[0][key])
            else:
                arrays.put(key, workspace.concatenate([chunk[key] for chunk in chunks]))
                for chunk in chunks:
                    workspace.release(chunk[key])
        adopted = {id(value) for value in arrays.values()}
        for chunk in chunks:
            for value in chunk.values():
                if id(value) not in adopted:
                    workspace.release(value)
    present_precision = [key for key in _HIGH_PRECISION_FIELDS if key in arrays]
    if present_precision and len(present_precision) != len(_HIGH_PRECISION_FIELDS):
        raise ValueError("NPZ high-precision fields must be provided as a complete x64..e64 set")
    for key in present_precision:
        if arrays[key].dtype != np.float64:
            raise ValueError(f"{key} must use float64")
    return arrays, static, list(chunks[0].keys())


def _has_high_precision(arrays: dict[str, np.ndarray]) -> bool:
    return all(key in arrays for key in _HIGH_PRECISION_FIELDS)


def _pose_from_arrays(arrays: dict[str, np.ndarray], index: int) -> np.ndarray:
    keys = _HIGH_PRECISION_POSE_FIELDS if _has_high_precision(arrays) else (
        "x", "y", "z", "a", "b", "c"
    )
    return np.asarray([arrays[key][index] for key in keys], dtype=np.float64)


def _sync_public_pose(arrays: dict[str, np.ndarray]) -> None:
    if not _has_high_precision(arrays):
        return
    for public, precise in _HIGH_PRECISION_MAP.items():
        arrays[public] = arrays[precise].astype(arrays[public].dtype, copy=False)


def _set_array_pose(arrays: dict[str, np.ndarray], index: int, pose: np.ndarray, e: float | None = None) -> None:
    values = tuple(float(value) for value in pose[:6])
    for public, value in zip(("x", "y", "z", "a", "b", "c"), values):
        arrays[public][index] = value
        precise = _HIGH_PRECISION_MAP.get(public)
        if precise is not None and precise in arrays:
            arrays[precise][index] = value
    if e is not None:
        arrays["e"][index] = float(e)
        if "e64" in arrays:
            arrays["e64"][index] = float(e)


def _json_manifest(value: np.ndarray) -> dict[str, Any]:
    if value.shape != ():
        raise ValueError("core_injection_manifest must be a 0-D JSON string")
    try:
        manifest = json.loads(str(value.item()))
    except (TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError("invalid core_injection_manifest JSON") from exc
    if not isinstance(manifest, dict) or manifest.get("format") not in {
        _INJECTION_FORMAT_V1,
        _INJECTION_FORMAT_V2,
    }:
        raise ValueError("unsupported core injection manifest format")
    if manifest.get("format") == _INJECTION_FORMAT_V2:
        expected = {
            "offset_kind": _OFFSET_KIND,
            "offset_frame": _OFFSET_FRAME,
            "abc_convention": _ABC_CONVENTION,
            "abc_semantics": _ABC_SEMANTICS,
            "offset_application": _OFFSET_APPLICATION,
        }
        mismatched = [
            name for name, value in expected.items()
            if manifest.get(name) != value
        ]
        if mismatched:
            raise ValueError(
                "unsupported core injection v2 semantics: " + ", ".join(mismatched)
            )
    return manifest


def _rotated_reference_offsets(
    a_deg: np.ndarray,
    b_deg: np.ndarray,
    c_deg: np.ndarray,
    offset: np.ndarray,
) -> np.ndarray:
    """Rotate a flat-reference command compensation by KUKA Rz(A)Ry(B)Rx(C)."""

    a = np.radians(np.asarray(a_deg, dtype=np.float64))
    b = np.radians(np.asarray(b_deg, dtype=np.float64))
    c = np.radians(np.asarray(c_deg, dtype=np.float64))
    x, y, z = np.asarray(offset, dtype=np.float64)
    ca, sa = np.cos(a), np.sin(a)
    cb, sb = np.cos(b), np.sin(b)
    cc, sc = np.cos(c), np.sin(c)
    return np.column_stack((
        ca * cb * x + (ca * sb * sc - sa * cc) * y
        + (ca * sb * cc + sa * sc) * z,
        sa * cb * x + (sa * sb * sc + ca * cc) * y
        + (sa * sb * cc - ca * sc) * z,
        -sb * x + cb * sc * y + cb * cc * z,
    ))


def _calibration_id(tool_offset: np.ndarray, resin_z: float) -> str:
    payload = json.dumps({
        "abc_convention": _ABC_CONVENTION,
        "abc_semantics": _ABC_SEMANTICS,
        "offset_application": _OFFSET_APPLICATION,
        "offset_frame": _OFFSET_FRAME,
        "offset_kind": _OFFSET_KIND,
        "resin_z_print_compensation_mm": float(resin_z),
        "tool_offset": [float(value) for value in tool_offset],
    }, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return "sha256:" + hashlib.sha256(payload).hexdigest()


def _decode_vocab(keys: np.ndarray, vals: np.ndarray) -> dict[int, str]:
    return {int(value): key.decode("utf-8").rstrip("\x00") for key, value in zip(keys, vals)}


def _ensure_role_vocab(static: dict[str, np.ndarray], name: str, code: int) -> None:
    roles = _decode_vocab(static["core_injection_role_vocab_keys"], static["core_injection_role_vocab_vals"])
    if name in roles.values():
        return
    if code in roles:
        raise ValueError(f"cannot add role {name!r}: code {code} is already in use")
    keys = static["core_injection_role_vocab_keys"]
    values = static["core_injection_role_vocab_vals"]
    static["core_injection_role_vocab_keys"] = np.append(keys, np.asarray([name.encode("utf-8")], dtype=keys.dtype))
    static["core_injection_role_vocab_vals"] = np.append(values, np.asarray([code], dtype=values.dtype))


def _code(vocab: dict[int, str], name: str) -> int:
    for value, text in vocab.items():
        if text == name:
            return value
    raise ValueError(f"NPZ vocabulary does not contain {name!r}")


def _row_keys(arrays: dict[str, np.ndarray]) -> list[str]:
    return list(arrays.keys())


def _row(arrays: dict[str, np.ndarray], index: int) -> dict[str, Any]:
    return {key: arrays[key][index].copy() for key in _row_keys(arrays)}


def _rows_array(rows: list[dict[str, Any]], arrays: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    if not rows:
        return {key: np.empty(0, dtype=value.dtype) for key, value in arrays.items()}
    return {key: np.asarray([row[key] for row in rows], dtype=arrays[key].dtype) for key in arrays}


def _replace(arrays: dict[str, np.ndarray], start: int, end: int, rows: list[dict[str, Any]]) -> None:
    if isinstance(arrays, _storage.DiskArrays):
        arrays.check_row_objects(len(rows))
        arrays.replace(start, end, _rows_array(rows, arrays))
        return
    resulting_rows = len(arrays["seq"]) - (end - start) + len(rows)
    if resulting_rows > _MAX_ESTIMATED_ROWS:
        raise ValueError(
            "local injection exceeds the safe in-memory row budget: "
            f"replacement would produce {resulting_rows:,} rows > {_MAX_ESTIMATED_ROWS:,}; "
            "use Core full export for this parameter magnitude"
        )
    replacement = _rows_array(rows, arrays)
    for key in _row_keys(arrays):
        arrays[key] = np.concatenate((arrays[key][:start], replacement[key], arrays[key][end:]))


def _sample_segment(start: np.ndarray, end: np.ndarray, e_start: float, delta_e: float,
                    *, raw: str, feed_mm_s: float, dt: float):
    start_values = [float(v) for v in start]
    end_values = [float(v) for v in end]
    if len(start_values) == 3:
        start_values.extend([0.0, 0.0, 0.0])
        end_values.extend([0.0, 0.0, 0.0])
    start_pos = Position(*start_values)
    end_pos = Position(*end_values)
    curve = GlobalCurveCommand(
        type="TRAVEL", cmd="SPLINE", start_pos=start_pos,
        control_points=[end_pos, end_pos, end_pos],
        e_val=float(e_start + delta_e), delta_e=float(delta_e),
        feedrate=float(feed_mm_s) * 60.0, line=0, raw=raw,
        constraints=[], original_moves=[],
    )
    return _storage.materialize_samples(sample_global_curve_iter(
        curve, dt=float(dt), target_velocity=float(feed_mm_s), t_acc=2.0, t_dec=2.0,
    ))


def _motion_rows(
    arrays, template, samples, block_id, role_code, move_type_code,
    tool_id=None, timing_category=_TIMING_TRAVEL,
):
    if isinstance(arrays, _storage.DiskArrays):
        arrays.check_row_objects(len(samples))
    rows = []
    for sample in samples:
        row = _row(arrays, template)
        _set_pose(
            row,
            np.asarray([
                sample.pos.x, sample.pos.y, sample.pos.z,
                sample.pos.a, sample.pos.b, sample.pos.c,
            ], dtype=np.float64),
            e=sample.e,
        )
        row["move_type"] = move_type_code
        row["event_flag"] = 0
        row["event_type"] = 0
        row["payload"] = np.asarray(b"", dtype=arrays["payload"].dtype)
        row["trigger_seq"] = -1
        row["path_end_flag"] = 0
        row["planned_time_s"] = 0.0
        if "timing_category" in row:
            row["timing_category"] = timing_category
        row["core_injection_block_id"] = block_id
        row["core_injection_role"] = role_code
        if tool_id is not None:
            row["tool_id"] = tool_id
        rows.append(row)
    return rows


def _wait_rows(arrays, template, pose, e_start, delta_e, duration, *, block_id, role_code,
               print_code, dt, path_end=False, timing_category=_TIMING_WAIT):
    count = max(1, int(math.ceil(max(float(duration), dt) / dt)))
    if isinstance(arrays, _storage.DiskArrays):
        arrays.check_row_objects(count)
    rows = []
    for index in range(1, count + 1):
        row = _row(arrays, template)
        ratio = index / count
        row_e = float(e_start + delta_e * ratio)
        _set_pose(row, np.asarray(pose, dtype=np.float64), e=row_e)
        row["move_type"] = print_code
        row["event_flag"] = 0
        row["event_type"] = 0
        row["payload"] = np.asarray(b"", dtype=arrays["payload"].dtype)
        row["trigger_seq"] = -1
        row["path_end_flag"] = 1 if path_end and index == count else 0
        row["planned_time_s"] = 0.0
        if "timing_category" in row:
            row["timing_category"] = timing_category
        row["core_injection_block_id"] = block_id
        row["core_injection_role"] = role_code
        rows.append(row)
    return rows


def _set_pose(row: dict[str, Any], pose: np.ndarray, e: float | None = None) -> None:
    values = tuple(float(value) for value in pose[:6])
    for public, value in zip(("x", "y", "z", "a", "b", "c"), values):
        row[public] = value
        precise = _HIGH_PRECISION_MAP.get(public)
        if precise is not None and precise in row:
            row[precise] = np.float64(value)
    if e is not None:
        row["e"] = float(e)
        if "e64" in row:
            row["e64"] = np.float64(e)


def _finite_and_lengths(arrays: dict[str, np.ndarray]) -> None:
    n = len(arrays["seq"])
    for key, value in arrays.items():
        if value.ndim == 1 and len(value) != n:
            raise ValueError(f"NPZ field length mismatch: {key}")
    finite_keys = ("x", "y", "z", "a", "b", "c", "e", "planned_time_s")
    if _has_high_precision(arrays):
        finite_keys += _HIGH_PRECISION_FIELDS
    for key in finite_keys:
        if not np.all(np.isfinite(arrays[key])):
            raise ValueError(f"NPZ field contains non-finite values: {key}")
    seq = arrays["seq"].astype(np.int64, copy=False)
    if n and (int(seq[0]) < 0 or not np.all(np.diff(seq) == 1)):
        raise ValueError("NPZ seq is not contiguous")


def _plan_startup_resin_segments(
    origin_pose: np.ndarray,
    target_pose: np.ndarray,
    *,
    xy_feed_mm_s: float,
    z_feed_mm_s: float = 10.0,
) -> list[tuple[np.ndarray, np.ndarray, float]]:
    """Plan collision-safe, Z-monotonic startup TRAVEL segments from origin to target.

    Combines first-layer height and resin Z compensation into one net move:
    - Same XY/ABC: single monotonic vertical segment (no up-then-down bounce).
    - Non-zero XY/ABC with target Z <= origin Z (typical negative compensation):
      travel horizontally at the higher origin Z first, then descend vertically.
    - Non-zero XY/ABC with target Z > origin Z:
      ascend vertically at origin first, then travel horizontally at target Z.
    """
    origin = np.asarray(origin_pose, dtype=np.float64)
    target = np.asarray(target_pose, dtype=np.float64)
    xy_dist = float(math.hypot(float(target[0] - origin[0]), float(target[1] - origin[1])))
    abc_diff = float(np.max(np.abs(target[3:6] - origin[3:6])))
    dz = float(target[2] - origin[2])
    has_xy_or_abc = xy_dist > 1e-6 or abc_diff > 1e-6
    has_z = abs(dz) > 1e-6
    if not has_xy_or_abc and not has_z:
        return []
    z_feed = max(1e-3, float(z_feed_mm_s))
    xy_feed = max(1e-3, min(float(xy_feed_mm_s), 20.0))
    if not has_xy_or_abc:
        return [(origin, target, z_feed)]
    if dz <= 1e-6:
        corner = target.copy()
        corner[2] = origin[2]
        segments = [(origin, corner, xy_feed)]
        if has_z:
            segments.append((corner, target, z_feed))
        return segments
    corner = origin.copy()
    corner[2] = target[2]
    return [
        (origin, corner, z_feed),
        (corner, target, xy_feed),
    ]


def _rebuild_resin(arrays, manifest, roles, move_types, new_value, base_value, dt, feed, event_vocab=None) -> bool:
    """Rebuild resin Z compensation; return True iff a new path_id was allocated."""
    block = next((item for item in manifest.get("blocks", []) if item.get("kind") == "resin_z_compensation"), None)
    if block is None:
        raise ValueError("manifest has no resin_z_compensation block")
    bid = int(block["id"])
    mask = arrays["core_injection_block_id"] == bid
    indices = np.flatnonzero(mask)
    comp_code = _code(roles, "resin_z_compensation")
    print_codes = {_code(move_types, name) for name in ("PRINT", "PRINT_FIT") if name in move_types.values()}
    travel_codes = {_code(move_types, name) for name in ("TRAVEL", "TRAVEL_FIT") if name in move_types.values()}
    effective = np.flatnonzero(
        (arrays["event_flag"] == 0)
        & np.isin(arrays["move_type"], list(print_codes))
    )
    if not len(effective):
        raise ValueError("cannot locate first effective print path for resin compensation")

    first_print = int(effective[0])
    # Check whether the prefix before the first effective print consists purely
    # of startup events and non-extruding resin startup TRAVEL moves (no tool
    # change or cut block).  When a real startup motion exists from origin to
    # the first layer height (e.g. Z 0 -> +0.5 mm), fold it together with the
    # resin Z compensation into one collision-safe, Z-monotonic move so the
    # robot never bounces upward before descending.
    can_fold_prefix = False
    first_travel_idx = -1
    prefix_has_travel = False
    if first_print > 0:
        prefix_bids = arrays["core_injection_block_id"][:first_print]
        prefix_events_mask = arrays["event_flag"][:first_print] != 0
        prefix_non_events = np.flatnonzero(~prefix_events_mask)
        forbidden_events: set[int] = set()
        if event_vocab:
            for ev_name in ("tool_change_cf", "tool_change_resin", "cut"):
                for ev_code, text in event_vocab.items():
                    if text == ev_name:
                        forbidden_events.add(int(ev_code))
        no_forbidden_events = (
            not forbidden_events
            or not np.any(
                prefix_events_mask
                & np.isin(arrays["event_type"][:first_print], list(forbidden_events))
            )
        )
        only_resin_or_unmarked_blocks = bool(np.all((prefix_bids == -1) | (prefix_bids == bid)))
        anchor_tool = int(arrays["tool_id"][first_print])
        if no_forbidden_events and only_resin_or_unmarked_blocks:
            if len(prefix_non_events) == 0:
                # Prefix contains only startup EVENT rows (e.g. after a previous
                # exact cancellation where net startup move was 0 mm, or a base
                # NPZ that omitted startup travel).  Insert monotonic startup
                # motion before any trailing extrude_reset event preceding print.
                can_fold_prefix = True
                prefix_has_travel = False
                reset_codes = {
                    int(ev_code)
                    for ev_code, text in (event_vocab or {}).items()
                    if text == "extrude_reset"
                }
                insert_idx = first_print
                while (
                    insert_idx > 0
                    and arrays["event_flag"][insert_idx - 1] != 0
                    and int(arrays["event_type"][insert_idx - 1]) in reset_codes
                ):
                    insert_idx -= 1
                first_travel_idx = insert_idx
            elif (
                bool(np.all(np.isin(arrays["move_type"][prefix_non_events], list(travel_codes))))
                and bool(np.all(arrays["tool_id"][prefix_non_events] == anchor_tool))
            ):
                origin_pose = _pose_from_arrays(arrays, 0)
                first_travel_idx = int(prefix_non_events[0])
                unmarked_travels = prefix_non_events[arrays["core_injection_block_id"][prefix_non_events] != bid]
                has_unmarked_motion = False
                if len(unmarked_travels):
                    pose_keys = _HIGH_PRECISION_POSE_FIELDS if _has_high_precision(arrays) else ("x", "y", "z", "a", "b", "c")
                    unmarked_poses = np.column_stack([arrays[k][unmarked_travels].astype(np.float64) for k in pose_keys])
                    has_unmarked_motion = bool(np.any(np.max(np.abs(unmarked_poses - origin_pose[None, :]), axis=1) > 1e-6))
                already_folded = int(arrays["core_injection_block_id"][first_travel_idx]) == bid
                if has_unmarked_motion or already_folded:
                    can_fold_prefix = True
                    prefix_has_travel = True

    if can_fold_prefix:
        origin_pose = _pose_from_arrays(arrays, 0)
        anchor_pose = _pose_from_arrays(arrays, first_print)
        target_pose = anchor_pose.copy()
        target_pose[2] += float(new_value) - float(base_value)
        template = int(first_travel_idx) if prefix_has_travel else max(0, int(first_travel_idx) - 1)
        travel_code = _code(move_types, "TRAVEL")
        tool_id = int(arrays["tool_id"][first_print])
        e_start = float(arrays["e64"][template] if "e64" in arrays else arrays["e"][template])
        segments = _plan_startup_resin_segments(
            origin_pose,
            target_pose,
            xy_feed_mm_s=float(feed),
            z_feed_mm_s=10.0,
        )
        allocated_new_pid = (not prefix_has_travel) and bool(segments)
        if prefix_has_travel:
            comp_path_id = int(arrays["path_id"][first_travel_idx])
        elif allocated_new_pid:
            comp_path_id = (
                int(np.max(arrays["path_id"][:first_travel_idx])) + 1
                if first_travel_idx > 0
                else 1
            )
        else:
            comp_path_id = int(arrays["path_id"][template])
        motion_rows: list[dict[str, Any]] = []
        for seg_start, seg_end, seg_feed in segments:
            samples = _sample_segment(
                seg_start,
                seg_end,
                e_start,
                0.0,
                raw="resin_z_print_compensation",
                feed_mm_s=seg_feed,
                dt=dt,
            )
            seg_rows = _motion_rows(
                arrays, template, samples, bid, comp_code, travel_code, tool_id
            )
            for row in seg_rows:
                row["path_id"] = comp_path_id
            motion_rows.extend(seg_rows)
        if motion_rows:
            motion_rows[-1]["path_end_flag"] = 1
        trailing_events = [
            _row(arrays, int(i))
            for i in range(first_travel_idx, first_print)
            if arrays["event_flag"][i] != 0
        ]
        _replace(arrays, first_travel_idx, first_print, motion_rows + trailing_events)
        return allocated_new_pid

    comp = np.flatnonzero(mask & (arrays["core_injection_role"] == comp_code))
    previous_compensation_path_id = int(arrays["path_id"][int(comp[0])]) if len(comp) else None
    if len(indices):
        block_effective = np.flatnonzero(
            mask
            & (arrays["event_flag"] == 0)
            & np.isin(arrays["move_type"], list(print_codes))
        )
        # Normal Core output: use the explicit block rows and replace only
        # the existing compensation travel.
        anchor_index = int(block_effective[0]) if len(block_effective) else int(effective[0])
        # A zero-valued Core resin block may contain only a post_anchor at
        # the first row. Its preceding pose is the effective print anchor.
        # With a zero-valued export Core records the semantic insertion point
        # as the first marker row (usually the next tool event), not as the
        # later first PRINT row.  Its predecessor is therefore the exact
        # `last_pose` Core used for direct full export.
        start_index = int(comp[0]) - 1 if len(comp) else int(indices[0]) - 1
        insert_at = int(comp[0]) if len(comp) else int(indices[0])
        remove_end = int(comp[-1]) + 1 if len(comp) else insert_at
    else:
        # Core deliberately emits no marker rows when the exported resin Z
        # compensation is zero. The manifest still defines the semantic
        # anchor as before_first_effective_print_path, so fall back to the
        # first effective print row and insert before it.
        anchor_index = int(effective[0])
        start_index = anchor_index - 1
        insert_at = anchor_index
        remove_end = anchor_index

    if start_index < 0:
        raise ValueError("resin compensation anchor has no preceding pose")
    start_pose = _pose_from_arrays(arrays, start_index)
    end_pose = start_pose.copy()
    end_pose[2] += float(new_value)
    template = int(start_index)
    rows = []
    if abs(float(new_value)) > 1e-9:
        samples = _sample_segment(start_pose, end_pose, 0.0, 0.0, raw="resin_z_print_compensation", feed_mm_s=10.0, dt=dt)
        rows = _motion_rows(arrays, template, samples, bid, comp_code, _code(move_types, "TRAVEL"), int(arrays["tool_id"][start_index]))
        # Core allocates this TRAVEL segment at the insertion point, rather
        # than after every later segment already present in the NPZ.
        compensation_path_id = int(np.max(arrays["path_id"][:insert_at])) + 1
        for row in rows:
            row["path_id"] = compensation_path_id
        rows[-1]["path_end_flag"] = 1
    if not rows and previous_compensation_path_id is not None:
        arrays["path_id"][arrays["path_id"] > previous_compensation_path_id] -= 1
    _replace(arrays, insert_at, remove_end, rows)
    return bool(rows) and previous_compensation_path_id is None


def _apply_global_transforms(
    arrays,
    manifest,
    roles,
    move_types,
    current_tool_offset,
    new_tool_offset,
    delta_resin,
    *,
    legacy_fixed_offset=False,
):
    role_names = np.array([roles[int(v)] for v in arrays["core_injection_role"]], dtype=object)
    non_event = arrays["event_flag"] == 0
    tool_mask = (
        (arrays["tool_id"] == 1)
        & non_event
        & ~np.isin(role_names, ("tool_change_pre", "tool_change_post"))
    )
    angle_keys = (
        ("a64", "b64", "c64") if _has_high_precision(arrays)
        else ("a", "b", "c")
    )
    rotated_delta = _rotated_reference_offsets(
        arrays[angle_keys[0]][tool_mask],
        arrays[angle_keys[1]][tool_mask],
        arrays[angle_keys[2]][tool_mask],
        (
            np.asarray(new_tool_offset, dtype=np.float64)
            if legacy_fixed_offset
            else np.asarray(new_tool_offset, dtype=np.float64)
            - np.asarray(current_tool_offset, dtype=np.float64)
        ),
    )
    if legacy_fixed_offset:
        rotated_delta -= np.asarray(current_tool_offset, dtype=np.float64)
    for axis, public in enumerate(("x", "y", "z")):
        precise = _HIGH_PRECISION_MAP.get(public) if _has_high_precision(arrays) else public
        arrays[precise][tool_mask] += rotated_delta[:, axis]
    if abs(delta_resin) <= 1e-12:
        _sync_public_pose(arrays)
        return
    resin = next(item for item in manifest.get("blocks", []) if item.get("kind") == "resin_z_compensation")
    bid = int(resin["id"])
    print_codes = {_code(move_types, name) for name in ("PRINT", "PRINT_FIT") if name in move_types.values()}
    candidates = np.flatnonzero(
        (arrays["core_injection_block_id"] == bid)
        & non_event & np.isin(arrays["move_type"], list(print_codes))
    )
    if not len(candidates):
        # Zero exported compensation has no row marker. Use the manifest's
        # semantic anchor instead of requiring a synthetic marker row.
        candidates = np.flatnonzero(
            non_event & np.isin(arrays["move_type"], list(print_codes))
        )
    if not len(candidates):
        raise ValueError("cannot locate first effective print path for resin compensation")
    anchor = int(candidates[0])
    index = np.arange(len(arrays["z"]))
    # Resin Z compensation is a world/print-coordinate correction. It must
    # also cover tool-change-pre rows: leaving those rows in the uncorrected
    # frame creates a full compensation-sized jump at a fiber->resin switch.
    # The only rows excluded here are the synthetic resin compensation travel
    # itself, whose endpoint already contains the requested offset.
    zmask = (index >= anchor) & non_event & (role_names != "resin_z_compensation")
    z_key = "z64" if _has_high_precision(arrays) else "z"
    arrays[z_key][zmask] += float(delta_resin)
    _sync_public_pose(arrays)


def _resin_extrusion_plans(arrays, manifest, roles, overrides, dt):
    requested = {key: overrides[key] for key in BOUNDARY_PARAMS if key in overrides}
    if not requested:
        return []
    catalog = manifest.get("resin_extrusion_boundaries", {})
    if catalog.get("format") != BOUNDARY_FORMAT:
        raise ValueError(
            "当前 Core NPZ 缺少实体树脂首末路径标识，无法保证排除 primeline；"
            "请使用更新后的 Core 从原 GCode 或 R/F 源 NPZ 重新导出。"
        )
    plans, seen = [], set()
    for entry in catalog.get("entries", []):
        parameter = entry.get("parameter")
        if parameter not in requested:
            continue
        layer = int(entry["layer"])
        identity = (parameter, layer)
        if identity in seen:
            raise ValueError("duplicate resin entity-layer extrusion boundary")
        seen.add(identity)
        value = float(requested[parameter])
        if not entry.get("available"):
            if value == 0.0:
                continue
            raise ValueError(f"第 {layer + 1} 层缺少可独立修改的 {parameter} 段，请重新导出并保留原预挤出/回抽段。")
        if abs(value - float(entry["distance_mm"])) <= 1e-9:
            continue
        role, sign = BOUNDARY_PARAMS[parameter]
        selected = (
            (arrays["core_injection_role"] == _code(roles, role))
            & (arrays["layer_index"] == int(entry["wait_layer"]))
            & (arrays["event_flag"] == 0) & (arrays["tool_id"] == 2)
        )
        if "src_line" in arrays:
            selected &= arrays["src_line"] == str(int(entry["source_line"])).encode("ascii")
        indices = np.flatnonzero(selected)
        if not len(indices) or int(indices[0]) == 0 or not np.all(np.diff(indices) == 1):
            raise ValueError("resin entity-layer extrusion boundary is missing or ambiguous")
        start, end = int(indices[0]), int(indices[-1])
        origin = _pose_from_arrays(arrays, start - 1)
        pose_keys = _HIGH_PRECISION_POSE_FIELDS if _has_high_precision(arrays) else ("x", "y", "z", "a", "b", "c")
        if any(not np.allclose(arrays[key][start:end + 1], origin[axis],
                               rtol=0.0, atol=1e-6) for axis, key in enumerate(pose_keys)):
            raise ValueError("resin boundary extrusion must be stationary")
        e_key = "e64" if _has_high_precision(arrays) else "e"
        actual_delta = float(arrays[e_key][end] - arrays[e_key][start - 1])
        if not math.isclose(actual_delta, sign * float(entry["distance_mm"]),
                            rel_tol=0.0, abs_tol=1e-5):
            raise ValueError("resin boundary extrusion does not match its source metadata")
        speed = float(entry["speed_mm_s"])
        if not math.isfinite(speed) or speed <= 0.0:
            raise ValueError("resin boundary extrusion speed must be positive and finite")
        count = max(1, int(math.ceil(max(value / speed, dt) / dt)))
        plans.append((entry, start, end, value, sign, speed, count))
    return plans


def _rebuild_resin_extrusion(arrays, static, roles, plans, dt):
    """Change only selected waits and preserve every later extrusion increment."""
    event_vocab = _decode_vocab(static["event_type_vocab_keys"], static["event_type_vocab_vals"])
    reset_code = _code(event_vocab, "extrude_reset")
    for entry, start, end, value, sign, speed, count in sorted(plans, key=lambda plan: plan[1], reverse=True):
        e_key = "e64" if _has_high_precision(arrays) else "e"
        initial_e = float(arrays[e_key][start - 1])
        old_delta = float(arrays[e_key][end]) - initial_e
        new_delta = sign * value
        rows = _wait_rows(
            arrays, start, _pose_from_arrays(arrays, start - 1),
            initial_e, new_delta, value / speed,
            block_id=int(arrays["core_injection_block_id"][start]),
            role_code=_code(roles, entry["role"]),
            print_code=int(arrays["move_type"][start]), dt=dt,
            path_end=bool(arrays["path_end_flag"][end]),
        )
        following = np.flatnonzero(
            ((arrays["event_flag"][end + 1:] != 0) & (arrays["event_type"][end + 1:] == reset_code))
            | (arrays["tool_id"][end + 1:] != 2)
        )
        stop = end + 1 + int(following[0]) if len(following) else len(arrays["seq"])
        difference = new_delta - old_delta
        for key in ("e", "e64"):
            if key in arrays:
                arrays[key][end + 1:stop] += difference
        _replace(arrays, start, end + 1, rows)
        entry["distance_mm"] = value


def _plan_resin_wipe_migrations(arrays, manifest, roles, move_types):
    """Recover the last resin layer's Y range for older marked Core files."""
    migrations = set()
    print_codes = [_code(move_types, name) for name in ("PRINT", "PRINT_FIT")
                   if name in move_types.values()]
    event_role = _code(roles, "tool_change_event")
    for block in manifest.get("blocks", []):
        if block.get("kind") != "tool_change":
            continue
        specification = block.get("resin_end_wipe")
        if specification is not None:
            if specification.get("policy") != RESIN_WIPE_POLICY:
                raise ValueError("unsupported resin end wipe policy")
            continue
        target = block.get("to_tool", block.get("target_tool_id"))
        if target is None or int(target) != 1:
            continue
        indices = np.flatnonzero(arrays["core_injection_block_id"] == int(block["id"]))
        events = indices[arrays["core_injection_role"][indices] == event_role]
        if not len(events) or not len(indices) or int(indices[0]) <= 0:
            continue
        stop = int(indices[0])
        if int(arrays["tool_id"][stop - 1]) != 2:
            continue
        other = np.flatnonzero(arrays["tool_id"][:stop] != 2)
        begin = int(other[-1]) + 1 if len(other) else 0
        moving = np.zeros(stop - begin, dtype=bool)
        for axis in ("x", "y", "z"):
            key = _HIGH_PRECISION_MAP[axis] if _has_high_precision(arrays) else axis
            moving[1:] |= np.abs(np.diff(arrays[key][begin:stop])) > 1e-9
        candidates = begin + np.flatnonzero(
            moving & (arrays["event_flag"][begin:stop] == 0)
            & np.isin(arrays["move_type"][begin:stop], print_codes)
        )
        if not len(candidates):
            continue
        layer = int(arrays["layer_index"][candidates[-1]])
        candidates = candidates[arrays["layer_index"][candidates] == layer]
        # Include the start of each moving sample, not stationary prime/retract.
        points = np.unique(np.concatenate((candidates, np.maximum(candidates - 1, begin))))
        y_key = "y64" if _has_high_precision(arrays) else "y"
        block["resin_end_wipe"] = {
            "policy": RESIN_WIPE_POLICY, "layer": layer,
            "y_min": float(np.min(arrays[y_key][points])),
            "y_max": float(np.max(arrays[y_key][points])),
            "resin_end_xy": _pose_from_arrays(arrays, int(candidates[-1]))[:2].tolist(),
        }
        migrations.add(int(block["id"]))
    return migrations


def _legacy_resin_tail_start(arrays, start, move_types, reset_code):
    """Recognize only the old straight 5/20 mm move after a reset anchor."""
    first = start + 1
    travel_code = _code(move_types, "TRAVEL")
    while first > 0 and arrays["event_flag"][first - 1] == 0 and int(
        arrays["move_type"][first - 1]
    ) == travel_code and int(arrays["tool_id"][first - 1]) == 2:
        first -= 1
    if first >= start or first < 2:
        return None
    if not (arrays["event_flag"][first - 2] != 0
            and int(arrays["event_type"][first - 2]) == reset_code):
        return None
    origin = _pose_from_arrays(arrays, first - 1)
    end = _pose_from_arrays(arrays, start)
    distance = float(np.linalg.norm(end[:3] - origin[:3]))
    if not any(abs(distance - known) < 1e-4 for known in (5.0, 20.0)):
        return None
    if not np.allclose(origin[2:], end[2:], rtol=0.0, atol=1e-6):
        return None
    direction = end[:3] - origin[:3]
    e_key = "e64" if _has_high_precision(arrays) else "e"
    if not np.allclose(arrays[e_key][first:start + 1], arrays[e_key][first - 1],
                       rtol=0.0, atol=1e-9):
        return None
    keys = _HIGH_PRECISION_POSE_FIELDS if _has_high_precision(arrays) else ("x", "y", "z", "a", "b", "c")
    poses = np.column_stack([arrays[key][first:start + 1] for key in keys])
    ratios = (poses[:, :3] - origin[:3]) @ direction / distance**2
    if (
        np.any(ratios < -1e-6) or np.any(ratios > 1.0 + 1e-6)
        or np.any(np.diff(ratios) < -1e-6)
        or not np.allclose(poses[:, :3], origin[:3] + ratios[:, None] * direction,
                           rtol=0.0, atol=1e-5)
        or not np.allclose(poses[:, 3:], origin[3:], rtol=0.0, atol=1e-6)
    ):
        return None
    return first


def _optional_code(vocab: dict[int, str], name: str) -> int | None:
    for value, text in vocab.items():
        if text == name:
            return int(value)
    return None


def _is_post_fiber_cut_tool_change(
    arrays,
    manifest: dict[str, Any],
    roles: dict[int, str],
    block: dict[str, Any],
    start_index: int,
    start_pose: np.ndarray,
    target_tool: int,
) -> bool:
    """Return True when switching fiber -> resin directly from a CUT high pose."""
    if int(target_tool) != 2 or block.get("resin_end_wipe") is not None:
        return False
    from_tool_raw = block.get("from_tool")
    from_tool = (
        int(from_tool_raw)
        if from_tool_raw is not None
        else int(arrays["tool_id"][start_index])
    )
    if from_tool != 1:
        return False
    if bool(block.get("after_fiber_cut", False)):
        return True
    cut_block_ids = {
        int(item["id"])
        for item in manifest.get("blocks", [])
        if item.get("kind") == "cut"
    }
    if not cut_block_ids:
        return False
    cut_action_code = _optional_code(roles, "cut_action")
    cut_event_code = _optional_code(roles, "cut_event")
    cut_roles = {c for c in (cut_action_code, cut_event_code) if c is not None}
    if not cut_roles:
        return False
    idx = int(start_index)
    while idx >= 0:
        bid = int(arrays["core_injection_block_id"][idx])
        role_val = int(arrays["core_injection_role"][idx])
        if int(arrays["event_flag"][idx]) != 0:
            if bid in cut_block_ids and role_val in cut_roles:
                return True
            idx -= 1
            continue
        pose = _pose_from_arrays(arrays, idx)
        if not np.allclose(pose, start_pose, rtol=0.0, atol=1e-5):
            return False
        if bid in cut_block_ids and role_val in cut_roles:
            return True
        idx -= 1
    return False


def _printed_max_ref_z_before(
    arrays,
    manifest: dict[str, Any],
    roles: dict[int, str],
    move_types: dict[int, str],
    block: dict[str, Any],
    start_index: int,
    new_offset: np.ndarray,
    new_resin: float,
) -> float | None:
    """Return highest already-printed Z in resin/part reference frame (+ new_resin)."""
    recorded = block.get("printed_max_ref_z")
    if recorded is not None:
        try:
            val = float(recorded)
            if math.isfinite(val):
                return val + float(new_resin)
        except (TypeError, ValueError):
            pass

    end = int(start_index) + 1
    if end <= 0:
        return None
    print_codes = [
        c for name in ("PRINT", "PRINT_FIT")
        if (c := _optional_code(move_types, name)) is not None
    ]
    if not print_codes:
        return None
    excluded_roles = [
        c for name in (
            "cut_event", "cut_action", "cut_post",
            "tool_change_pre", "tool_change_event",
            "tool_change_bridge", "tool_change_post",
            "resin_z_compensation",
        )
        if (c := _optional_code(roles, name)) is not None
    ]
    event_flag = np.asarray(arrays["event_flag"][:end])
    move_type = np.asarray(arrays["move_type"][:end])
    role_arr = np.asarray(arrays["core_injection_role"][:end])
    candidate = (event_flag == 0) & np.isin(move_type, print_codes)
    if excluded_roles:
        candidate &= ~np.isin(role_arr, excluded_roles)
    if not np.any(candidate):
        return None

    use_hp = _has_high_precision(arrays)
    x = np.asarray(arrays["x64" if use_hp else "x"][:end], dtype=np.float64)
    y = np.asarray(arrays["y64" if use_hp else "y"][:end], dtype=np.float64)
    z = np.asarray(arrays["z64" if use_hp else "z"][:end], dtype=np.float64)
    path_id = np.asarray(arrays["path_id"][:end])
    moving = np.zeros(end, dtype=bool)
    if end >= 2:
        step = np.sqrt(np.diff(x) ** 2 + np.diff(y) ** 2 + np.diff(z) ** 2)
        same_seg = (
            candidate[:-1]
            & candidate[1:]
            & (path_id[:-1] == path_id[1:])
            & (step > 1e-6)
        )
        moving[:-1] |= same_seg
        moving[1:] |= same_seg
    spatial_print = candidate & moving
    if not np.any(spatial_print):
        return None

    ref_z = z[spatial_print].copy()
    if np.any(np.abs(new_offset) > 1e-12):
        tools = np.asarray(arrays["tool_id"][:end])[spatial_print]
        fiber_mask = tools == 1
        if np.any(fiber_mask):
            a = np.asarray(arrays["a64" if use_hp else "a"][:end], dtype=np.float64)[spatial_print][fiber_mask]
            b = np.asarray(arrays["b64" if use_hp else "b"][:end], dtype=np.float64)[spatial_print][fiber_mask]
            c = np.asarray(arrays["c64" if use_hp else "c"][:end], dtype=np.float64)[spatial_print][fiber_mask]
            ref_z[fiber_mask] -= _rotated_reference_offsets(a, b, c, new_offset)[:, 2]
    return float(np.max(ref_z))


def _rebuild_tool(arrays, manifest, roles, move_types, block, new_offset, safe_lift, dt, feed,
                  legacy_tail_reset_code=None, new_resin: float = 0.0):
    """Rebuild the Core-generated pre-tool rows and post-event RSI bridge."""
    bid = int(block["id"])
    pre_code = _code(roles, "tool_change_pre")
    event_code = _code(roles, "tool_change_event")
    mask = arrays["core_injection_block_id"] == bid
    indices = np.flatnonzero(mask)
    events = np.flatnonzero(mask & (arrays["core_injection_role"] == event_code))
    if not len(indices) or not len(events):
        raise ValueError(f"tool block {bid} is incomplete")
    event_index = int(events[0])
    pre = np.flatnonzero(mask & (arrays["core_injection_role"] == pre_code))
    remove_start = int(pre[0]) if len(pre) else event_index
    start_index = int(indices[0]) - 1
    while start_index >= 0 and int(arrays["event_flag"][start_index]) != 0:
        start_index -= 1
    if start_index < 0:
        raise ValueError(f"tool block {bid} has no preceding pose")
    if legacy_tail_reset_code is not None and start_index == remove_start - 1:
        legacy_start = _legacy_resin_tail_start(
            arrays, start_index, move_types, legacy_tail_reset_code,
        )
        if legacy_start is not None:
            remove_start = legacy_start
            start_index = legacy_start - 1
    start = _pose_from_arrays(arrays, start_index)
    specification = block.get("resin_end_wipe")
    if legacy_tail_reset_code is not None and specification is not None and not np.allclose(
        start[:2], specification["resin_end_xy"], rtol=0.0, atol=1e-5,
    ):
        raise ValueError(
            "cannot identify the legacy resin layer-end travel; re-export this Core NPZ "
            "instead of replacing an unmarked source route"
        )
    start_e = float(arrays["e64"][start_index] if "e64" in arrays else arrays["e"][start_index])
    # Core manifests record tool changes as ``from_tool`` / ``to_tool``.
    # ``target_tool_id`` is accepted only for compatibility with older
    # experimental manifests. Never guess here: defaulting every block to
    # tool 1 makes a fiber->resin change use the fiber sign and applies the
    # head offset twice.
    target_tool_raw = block.get("to_tool", block.get("target_tool_id"))
    if target_tool_raw is None:
        raise ValueError(f"tool block {bid} has no target tool")
    target_tool = int(target_tool_raw)
    wiped = start.copy()
    if specification is not None:
        wiped[1] = wipe_target_y(start[1], specification)
    # Lift vertically at the current (optionally wiped) pose.  The head-offset
    # horizontal component is no longer moved before the lift; it is merged
    # into the single post-event bridge travel to the next path start, whose
    # destination already carries the target-head frame.
    # When switching fiber -> resin directly after a fiber CUT lift, reuse the
    # CUT high pose and only top up the shortfall needed so both heads clear
    # the highest printed surface by ``safe_lift``.
    effective_safe_lift = max(0.0, float(safe_lift))
    if _is_post_fiber_cut_tool_change(
        arrays, manifest, roles, block, start_index, start, target_tool
    ):
        ref_max_z = _printed_max_ref_z_before(
            arrays, manifest, roles, move_types, block, start_index,
            new_offset, new_resin,
        )
        if ref_max_z is None:
            ref_max_z = float(start[2]) - float(new_offset[2])
        target_z = max(
            float(start[2]),
            float(ref_max_z) + effective_safe_lift,
            float(ref_max_z) + float(new_offset[2]) + effective_safe_lift,
        )
        effective_safe_lift = max(0.0, target_z - float(start[2]))
    lifted = wiped.copy()
    lifted[2] += effective_safe_lift
    target = lifted.copy()
    rows = []
    if specification is not None:
        samples = _sample_segment(
            start, wiped, start_e, 0.0,
            raw="resin_layer_end_y_wipe", feed_mm_s=feed, dt=dt,
        )
        rows.extend(_motion_rows(
            arrays, event_index, samples, bid, pre_code,
            _code(move_types, "TRAVEL"), int(arrays["tool_id"][start_index]),
        ))
    if effective_safe_lift > 1e-9:
        samples = _sample_segment(
            wiped, lifted, start_e, 0.0,
            raw="tool_change_safe_lift", feed_mm_s=feed, dt=dt,
        )
        rows.extend(_motion_rows(
            arrays, event_index, samples, bid, pre_code,
            _code(move_types, "TRAVEL"), int(arrays["tool_id"][start_index]),
        ))
    if rows:
        rows[-1]["path_end_flag"] = 1
    _replace(arrays, remove_start, int(pre[-1]) + 1 if len(pre) else event_index, rows)

    # Rebuild the event-to-RSI bridge as a separate synthetic region.  Older
    # Core files have no bridge marker; insert it before their first ordinary
    # post-tool motion so they become safe on the first local injection too.
    mask = arrays["core_injection_block_id"] == bid
    event_index = int(np.flatnonzero(mask & (arrays["core_injection_role"] == event_code))[0])
    bridge_code = _code(roles, "tool_change_bridge")
    bridge = np.flatnonzero(mask & (arrays["core_injection_role"] == bridge_code))
    scan_from = int(bridge[-1]) + 1 if len(bridge) else event_index + 1
    while scan_from < len(arrays["seq"]) and arrays["event_flag"][scan_from] != 0:
        scan_from += 1
    travel_code = _code(move_types, "TRAVEL")
    merge_end = scan_from
    if scan_from < len(arrays["seq"]):
        old_end = _pose_from_arrays(arrays, scan_from)
        # Older outputs bridge vertically below the lifted event pose, i.e.
        # back to the previous path end.  New outputs already bridge to the
        # post-change travel destination and must keep their next waypoint.
        returns_to_previous_end = (
            np.allclose(old_end[:2], wiped[:2], rtol=0.0, atol=1e-5)
            and np.allclose(old_end[3:], target[3:], rtol=0.0, atol=1e-6)
            and old_end[2] < target[2] - 1e-6
        )
    else:
        returns_to_previous_end = False
    if returns_to_previous_end:
        post_code = _code(roles, "tool_change_post")
        source_line = bytes(arrays["src_line"][scan_from]).split(b"\x00", 1)[0]
        e_key = "e64" if "e64" in arrays else "e"
        e_value = float(arrays[e_key][scan_from])
        while (
            merge_end < len(arrays["seq"])
            and arrays["event_flag"][merge_end] == 0
            and int(arrays["move_type"][merge_end]) == travel_code
            and int(arrays["core_injection_block_id"][merge_end]) == bid
            and int(arrays["core_injection_role"][merge_end]) == post_code
            and bytes(arrays["src_line"][merge_end]).split(b"\x00", 1)[0] == source_line
            and abs(float(arrays[e_key][merge_end]) - e_value) <= 1e-9
        ):
            merge_end += 1
        # Legacy Core bridged to the old path end, then sampled the post-change
        # travel.  Collapse only one unambiguous travel command into the bridge.
        if b"-" in source_line:
            merge_end = scan_from
    bridge_rows = []
    if scan_from < len(arrays["seq"]):
        end_index = merge_end - 1 if merge_end > scan_from else scan_from
        end = _pose_from_arrays(arrays, end_index)
        e_start = float(arrays["e64"][event_index] if "e64" in arrays else arrays["e"][event_index])
        samples = _sample_segment(target, end, e_start, 0.0, raw="tool_change_post_bridge", feed_mm_s=feed, dt=dt)
        template = scan_from if merge_end > scan_from or not len(bridge) else int(bridge[0])
        bridge_rows = _motion_rows(
            arrays, template, samples, bid, bridge_code, travel_code,
            tool_id=int(arrays["tool_id"][event_index]),
        )
        if bridge_rows:
            path_end_source = merge_end - 1 if merge_end > scan_from else (
                int(bridge[-1]) if len(bridge) else None
            )
            bridge_rows[-1]["path_end_flag"] = (
                int(arrays["path_end_flag"][path_end_source])
                if path_end_source is not None else 0
            )
    if len(bridge):
        _replace(arrays, int(bridge[0]), max(int(bridge[-1]) + 1, merge_end), bridge_rows)
    elif bridge_rows:
        insert_at = event_index + 1
        while insert_at < len(arrays["seq"]) and arrays["event_flag"][insert_at] != 0:
            insert_at += 1
        _replace(arrays, insert_at, max(insert_at, merge_end), bridge_rows)

    mask = arrays["core_injection_block_id"] == bid
    event_index = int(np.flatnonzero(mask & (arrays["core_injection_role"] == event_code))[0])
    # The bridge joins the first retained post-change travel sample. Keep the
    # remaining tool_change_post samples at their original travel positions.
    _set_pose(_row(arrays, event_index), target)
    _set_array_pose(arrays, event_index, target)


def _rebuild_cut(
    arrays, static, manifest, roles, move_types, block,
    new_lift, new_retract_ratio, new_retract_delay, new_travel_delay, dt, feed,
):
    """Rebuild the CUT handshake with the canonical Core row contract."""
    bid = int(block["id"])
    mask = arrays["core_injection_block_id"] == bid
    indices = np.flatnonzero(mask)
    cut_code = _code(roles, "cut_event")
    action_code = _code(roles, "cut_action")
    post_code = _code(roles, "cut_post")
    cut_events = np.flatnonzero(mask & (arrays["core_injection_role"] == cut_code))
    if not len(indices) or not len(cut_events):
        raise ValueError(f"CUT block {bid} is incomplete")
    event_index = int(cut_events[0])
    event_vocab = _decode_vocab(static["event_type_vocab_keys"], static["event_type_vocab_vals"])
    cut_event_code = _code(event_vocab, "cut")
    reset_code = _code(event_vocab, "extrude_reset")
    reset_events = [
        int(i) for i in np.flatnonzero(
            mask & (arrays["event_flag"] != 0)
            & (arrays["event_type"] == reset_code)
        )
    ]
    resets = [index for index in reset_events if index > event_index]
    if len(resets) < 2:
        raise ValueError(f"CUT block {bid} does not contain the full post-CUT reset sequence")
    # Current Core output opens the block with a reset anchor in front of the
    # lift; legacy output goes straight from the path end to the CUT event.
    anchor_reset = max(
        (index for index in reset_events if index < event_index), default=None)

    old_indices = [int(i) for i in indices]
    cut_line = str(int(block.get("source_line", -1))).encode("ascii")
    anchor_code = _code(roles, "post_anchor")
    # The first two resets are emitted by Core's CUT post sequence.  Later
    # resets belong to the following external source command and must be kept.
    last_reset = resets[1]
    region_start = int(indices[0])
    region_end = int(indices[-1])
    # Core emits a bare ``block_id == -1`` hold-dwell tail after the CUT block:
    # the fiber head stays parked at the CUT high pose while the retract/travel
    # delays finish, before the next tool change.  Those rows carry no block
    # marker, so the global fiber compensation treats them as ordinary print
    # moves and lands them back on the uncompensated surface.  Base files keep
    # them level with ``cut_action``; the rebuild must do the same or a full
    # lift-sized discontinuity appears at the block boundary.  Extend the
    # rebuild region across that contiguous same-path, same-tool, non-event
    # dwell so its rows are re-posed to ``high`` like the in-block tail.
    cut_tool = int(arrays["tool_id"][event_index])
    cut_path = int(arrays["path_id"][event_index])
    extension_end = region_end + 1
    while extension_end < len(arrays["seq"]):
        i = extension_end
        if (
            int(arrays["core_injection_block_id"][i]) == -1
            and int(arrays["event_flag"][i]) == 0
            and int(arrays["tool_id"][i]) == cut_tool
            and int(arrays["path_id"][i]) == cut_path
        ):
            extension_end += 1
            continue
        # Keep a contiguous reset/event anchor (still same path) inside the
        # dwell, but stop at the first real row that leaves it.
        if (
            int(arrays["core_injection_block_id"][i]) == -1
            and int(arrays["event_flag"][i]) != 0
            and int(arrays["tool_id"][i]) == cut_tool
            and int(arrays["path_id"][i]) == cut_path
        ):
            extension_end += 1
            continue
        break
    region_end = extension_end - 1
    tail = [int(i) for i in old_indices if int(i) > last_reset]
    tail.extend(
        int(i) for i in range(region_start, region_end + 1)
        if int(i) > last_reset and int(arrays["core_injection_block_id"][i]) != bid
    )
    tail.sort()

    def _line(index):
        value = arrays["src_line"][index]
        return bytes(value).split(b"\x00", 1)[0]

    source_action_path_end = any(
        int(arrays["path_end_flag"][index]) != 0
        and int(arrays["core_injection_role"][index]) == action_code
        for index in old_indices
    )
    preserved = [
        index for index in tail
        if _line(index) != cut_line
        or int(arrays["core_injection_role"][index]) == anchor_code
    ]
    connector = [
        index for index in preserved
        if int(arrays["core_injection_role"][index]) == post_code
    ]
    connector_set = set(connector)

    # Events are intentionally excluded from the global fiber compensation.
    # In the current layout the first block row is therefore a reset event at
    # the uncompensated path end, not the low pose used by the rebuilt lift.
    # Take the first non-event row after that anchor.  Legacy files start with
    # the CUT event itself, so their low pose is the row immediately before it.
    if anchor_reset is not None:
        low_candidates = [
            int(index) for index in indices
            if anchor_reset < int(index) < event_index
            and int(arrays["event_flag"][index]) == 0
        ]
        if not low_candidates:
            raise ValueError(f"CUT block {bid} has no lifted-path anchor")
        block_start = low_candidates[0]
    else:
        block_start = int(indices[0])
        if int(arrays["event_flag"][block_start]) != 0:
            if block_start <= 0:
                raise ValueError(f"CUT block {bid} has no preceding low pose")
            block_start -= 1
    low = _pose_from_arrays(arrays, block_start)
    # A reset anchor re-bases trajectory E to zero, so the lift starts at 0
    # instead of the raw path E.
    low_e = 0.0 if anchor_reset is not None else float(
        arrays["e64"][block_start] if "e64" in arrays else arrays["e"][block_start])
    high = low.copy()
    if int(arrays["tool_id"][event_index]) == 1:
        # Fiber CUT rises at fixed X/Y while its pose returns to the calibrated
        # flat-print reference. _sample_segment couples both changes in time.
        high[2] += float(new_lift)
        high[3:] = 0.0
    else:
        high[:3] += _rotated_reference_offsets(
            np.asarray([low[3]], dtype=np.float64),
            np.asarray([low[4]], dtype=np.float64),
            np.asarray([low[5]], dtype=np.float64),
            np.asarray((0.0, 0.0, float(new_lift)), dtype=np.float64),
        )[0]
    template = event_index
    print_code = _code(move_types, "PRINT")
    travel_code = _code(move_types, "TRAVEL")
    # Only the pre-CUT reset anchor is carried over; the CUT event and its
    # lift/hold rows are regenerated below.  Current Core output dispatches
    # CUT at the start of the lift, while legacy output places it before the
    # lift as well.  Copying pre-event rows would duplicate local motion.
    rows = []
    if anchor_reset is not None:
        rows.append(_row(arrays, anchor_reset))
        rows.extend(_wait_rows(
            arrays, template, low, 0.0, 0.0, dt,
            block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
            timing_category=_TIMING_CUT,
        ))
    cut_row = _row(arrays, event_index)
    if (int(cut_row["event_flag"]) != 0
            and int(cut_row["event_type"]) == cut_event_code):
        source_payload = bytes(
            cut_row["payload"]).split(b"\x00", 1)[0].decode("ascii")
        cut_row["payload"] = cut_sync_payload(
            source_payload, expected_syncs=2).encode("ascii")
    # The CUT event precedes the lift.  Firmware starts the actuator descent
    # while RSI is still moving through the generated local Z lift.
    _set_pose(cut_row, low, e=low_e)
    rows.append(cut_row)

    if new_lift > 1e-9:
        samples = _sample_segment(
            low, high, low_e, float(new_lift), raw="cut_lift_feed",
            feed_mm_s=feed, dt=dt,
        )
        rows.extend(_motion_rows(
            arrays, template, samples, bid, post_code, travel_code,
            int(arrays["tool_id"][event_index]), _TIMING_CUT,
        ))

    # The two injectable delays are anchored to firmware completion, not to
    # path end: each post-sync hold only starts after the matching extrude_sync
    # barrier reports EVDONE.  retract_delay_s sits between the +L lift sync
    # (which already requires CUT done) and the reset/retract; travel_delay_s
    # sits between the -L retract sync and the reset/travel.
    def _sync_row(e_value):
        row = _row(arrays, event_index)
        _set_pose(row, high, e=float(e_value))
        row["event_type"] = _code(event_vocab, "extrude_sync")
        row["payload"] = sync_payload(int(row["tool_id"]), e_value, 30.0).encode("ascii")
        row["core_injection_role"] = action_code
        row["path_end_flag"] = 0
        return row

    def _reset_row(index, e_value):
        row = _row(arrays, index)
        _set_pose(row, high, e=float(e_value))
        row["core_injection_block_id"] = bid
        row["core_injection_role"] = action_code
        return row

    # Confirm the lifted feed (and the CUT behind it) before the delay.
    rows.append(_sync_row(float(new_lift)))
    if new_retract_delay > 1e-9:
        rows.extend(_wait_rows(
            arrays, template, high, float(new_lift), 0.0, float(new_retract_delay),
            block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
            timing_category=_TIMING_CUT,
        ))

    rows.append(_reset_row(resets[0], float(new_lift)))
    rows.extend(_wait_rows(
        arrays, template, high, 0.0, 0.0, dt,
        block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
        timing_category=_TIMING_CUT,
    ))
    retract_mm = max(0.0, float(new_lift) * float(new_retract_ratio))
    retract_target_e = 0.0 if retract_mm <= 1e-9 else -retract_mm
    if retract_mm > 1e-9:
        retract_duration_s = retract_mm / max(feed, 1e-9)
        rows.extend(_wait_rows(
            arrays, template, high, 0.0, -retract_mm, retract_duration_s,
            block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
            timing_category=_TIMING_CUT,
        ))
    # Confirm the retract reached -(ratio*L) before the travel delay.
    rows.append(_sync_row(retract_target_e))
    if new_travel_delay > 1e-9:
        rows.extend(_wait_rows(
            arrays, template, high, retract_target_e, 0.0, float(new_travel_delay),
            block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
            timing_category=_TIMING_CUT,
        ))
    rows.append(_reset_row(resets[1], retract_target_e))
    rows.extend(_wait_rows(
        arrays, template, high, 0.0, 0.0, dt,
        block_id=bid, role_code=action_code, print_code=print_code, dt=dt,
        timing_category=_TIMING_CUT,
    ))

    if source_action_path_end:
        for row in reversed(rows):
            if int(row["event_flag"]) == 0 and int(row["core_injection_role"]) == action_code:
                row["path_end_flag"] = 1
                break
    generated_connector = []
    if connector:
        connector_end_pose = _pose_from_arrays(arrays, connector[-1])
        connector_samples = _sample_segment(
            high, connector_end_pose, 0.0, 0.0, raw="cut_post_connector",
            feed_mm_s=20.0, dt=dt,
        )
        generated_connector = _motion_rows(
            arrays, connector[0], connector_samples, bid, post_code,
            travel_code, int(arrays["tool_id"][connector[0]]),
        )
        if any(int(arrays["path_end_flag"][index]) != 0 for index in connector):
            generated_connector[-1]["path_end_flag"] = 1
    connector_inserted = False
    for index in preserved:
        if index in connector_set:
            if not connector_inserted:
                rows.extend(generated_connector)
                connector_inserted = True
            continue
        row = _row(arrays, index)
        # Re-pose retained tail rows (including interleaved events such as
        # external_npz_path_reset) to the rebuilt high pose (or connector end
        # when after a connector) so downstream blocks never observe stale
        # uncompensated event coordinates before _repair runs.
        if int(row["core_injection_role"]) != anchor_code:
            target_pose = (
                _pose_from_arrays(arrays, connector[-1])
                if connector_inserted and connector
                else high
            )
            _set_pose(row, target_pose)
        rows.append(row)

    _replace(arrays, int(indices[0]), region_end + 1, rows)



def _reassign_path_ids(arrays, roles, move_types, base_resin, new_resin, *, inserted_new_path_id: bool | None = None):
    """Recreate Core path-id allocation after local block replacement."""
    print_codes = {
        _code(move_types, name)
        for name in ("PRINT", "PRINT_FIT")
        if name in move_types.values()
    }
    none_code = _code(roles, "none") if "none" in roles.values() else None
    normal = np.flatnonzero(
        (arrays["event_flag"] == 0)
        & np.isin(arrays["move_type"], list(print_codes))
        & ((arrays["core_injection_role"] == none_code) if none_code is not None else True)
    )
    if not len(normal):
        normal = np.flatnonzero(
            (arrays["event_flag"] == 0)
            & np.isin(arrays["move_type"], list(print_codes))
            & (arrays["core_injection_role"] != _code(roles, "resin_z_compensation"))
        )
    if not len(normal):
        return
    base_has_resin = abs(float(base_resin)) > 1e-9
    new_has_resin = abs(float(new_resin)) > 1e-9
    should_shift = (
        bool(inserted_new_path_id)
        if inserted_new_path_id is not None
        else (not base_has_resin and new_has_resin)
    )
    if not should_shift:
        for index in np.flatnonzero(arrays["path_end_flag"] != 0):
            if np.any((arrays["event_flag"][index + 1:] == 0) & (arrays["path_id"][index + 1:] == arrays["path_id"][index])):
                arrays["path_end_flag"][index] = 0
        return
    comp_code = _code(roles, "resin_z_compensation")
    comp_rows = np.flatnonzero(arrays["core_injection_role"] == comp_code)
    if not len(comp_rows):
        raise ValueError("rebuilt resin compensation rows are missing")
    compensation_path_id = int(arrays["path_id"][int(comp_rows[0])])
    for index in range(len(arrays["path_id"])):
        if int(arrays["core_injection_role"][index]) != comp_code and int(arrays["path_id"][index]) >= compensation_path_id and not (int(arrays["core_injection_role"][index]) in (_code(roles, "tool_change_pre"), _code(roles, "tool_change_event")) and int(arrays["path_id"][index]) == compensation_path_id):
            arrays["path_id"][index] += 1
    for index in np.flatnonzero(arrays["path_end_flag"] != 0):
        if np.any((arrays["event_flag"][index + 1:] == 0) & (arrays["path_id"][index + 1:] == arrays["path_id"][index])):
            arrays["path_end_flag"][index] = 0
    return



def _repair(arrays, dt):
    arrays["seq"] = np.arange(len(arrays["seq"]), dtype=arrays["seq"].dtype)
    event_mask = arrays["event_flag"] != 0
    for index in np.flatnonzero(event_mask):
        if index > 0:
            _set_array_pose(arrays, index, _pose_from_arrays(arrays, index - 1), e=float(
                arrays["e64"][index - 1] if "e64" in arrays else arrays["e"][index - 1]
            ))
    values = np.zeros(len(arrays["seq"]), dtype=arrays["planned_time_s"].dtype)
    trajectory_count = 0
    for index in range(len(values)):
        if event_mask[index]:
            if index:
                values[index] = values[index - 1]
        else:
            values[index] = float(trajectory_count) * float(dt)
            trajectory_count += 1
    arrays["planned_time_s"] = values
    trigger_dtype = arrays["trigger_seq"].dtype
    arrays["trigger_seq"] = np.where(
        event_mask,
        arrays["seq"].astype(trigger_dtype),
        np.array(-1, dtype=trigger_dtype),
    )
    _sync_public_pose(arrays)
    _finite_and_lengths(arrays)
    if not np.all(np.diff(arrays["planned_time_s"]) >= -1e-6):
        raise ValueError("planned_time_s is not monotonic")


def _output_parts(output: Path, count: int) -> list[Path]:
    match = _PART_RE.match(output.stem)
    base = output.parent / match.group("base") if match else output.with_suffix("")
    if count == 1:
        return [output if output.suffix == ".npz" else output.with_suffix(".npz")]
    return [Path(f"{base}_part{i:04d}.npz") for i in range(count)]


def _atomic_write(parts, arrays, static, sizes, key_order):
    temporary = []
    offset = 0
    try:
        for target, size in zip(parts, sizes):
            target.parent.mkdir(parents=True, exist_ok=True)
            fd, raw = tempfile.mkstemp(prefix=f".{target.name}.", suffix=".tmp", dir=target.parent)
            Path(raw).unlink(missing_ok=True)
            temp = Path(raw)
            row_payload = {key: value[offset:offset + size] for key, value in arrays.items()}
            payload = {}
            for key in key_order:
                if key in row_payload:
                    payload[key] = row_payload[key]
                elif key in static:
                    payload[key] = static[key]
            for key, value in row_payload.items():
                payload.setdefault(key, value)
            for key, value in static.items():
                payload.setdefault(key, value)
            with open(temp, "wb") as stream:
                np.savez_compressed(stream, **payload)
            temporary.append((temp, target))
            offset += size
        for temp, target in temporary:
            temp.replace(target)
    finally:
        for temp, _ in temporary:
            temp.unlink(missing_ok=True)


def _timing_sidecar(path: Path) -> Path:
    stem = _PART_RE.match(path.stem)
    name = stem.group("base") if stem else path.stem
    return path.parent / f"{name}.timing.json"


def _offset_sidecar(path: Path) -> Path:
    stem = _PART_RE.match(path.stem)
    name = stem.group("base") if stem else path.stem
    return path.parent / f"{name}.offset.json"


def _write_offset_metadata(path: Path, manifest: dict[str, Any]) -> Path:
    base = manifest["base_parameters"]
    target = _offset_sidecar(path)
    payload = {
        "format": _INJECTION_FORMAT_V2,
        "schema_version": 2,
        "injection_state": manifest["injection_state"],
        "offset_kind": manifest["offset_kind"],
        "offset_frame": manifest["offset_frame"],
        "abc_convention": manifest["abc_convention"],
        "abc_semantics": manifest["abc_semantics"],
        "offset_application": manifest["offset_application"],
        "calibration_id": manifest["calibration_id"],
        "injected_at": manifest["injected_at"],
        "tool_offset": [float(value) for value in base["tool_offset"]],
        "resin_z_print_compensation_mm": float(
            base["resin_z_print_compensation_mm"]
        ),
        **{key: float(base[key]) for key in BOUNDARY_PARAMS if key in base},
    }
    fd, raw = tempfile.mkstemp(
        prefix=f".{target.name}.", suffix=".tmp", dir=target.parent
    )
    temporary = Path(raw)
    try:
        with open(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)
    return target


def _cut_sync_waits(arrays, static, firmware_time_s):
    vocab = _decode_vocab(
        static["event_type_vocab_keys"], static["event_type_vocab_vals"]
    )
    pending_cut_time = None
    waits = []
    for index in np.flatnonzero(arrays["event_flag"] != 0):
        event_type = vocab.get(int(arrays["event_type"][index]), "")
        event_time = float(arrays["planned_time_s"][index])
        if event_type == "cut":
            payload = bytes(arrays["payload"][index]).split(b"\x00", 1)[0]
            if b"sync_v1:2" in payload.split():
                if pending_cut_time is not None:
                    raise ValueError("CUT is missing its first extrude_sync")
                pending_cut_time = event_time
        elif event_type == "extrude_sync" and pending_cut_time is not None:
            overlap = max(0.0, event_time - pending_cut_time)
            waits.append({
                "trigger_seq": int(arrays["trigger_seq"][index]),
                "overlap_s": overlap,
                "planned_wait_s": max(0.0, firmware_time_s - overlap),
            })
            pending_cut_time = None
    if pending_cut_time is not None:
        raise ValueError("CUT is missing its first extrude_sync")
    return waits


def _infer_timing_categories(
    arrays: dict[str, np.ndarray], static: dict[str, np.ndarray],
) -> np.ndarray | None:
    """Derive per-row timing categories when an input Core NPZ omits them.

    Follows the same print/travel/wait/cut/event semantics as npz_exporter so
    external slicer Core NPZs produce identical version-3 timing sidecars
    without altering the trajectory NPZ schema.
    """
    n = len(arrays["seq"])
    if n == 0:
        return np.empty(0, dtype=np.uint8)
    move_keys = static.get("move_type_vocab_keys")
    move_vals = static.get("move_type_vocab_vals")
    if move_keys is None or move_vals is None:
        return None
    move_by_name = {
        name: code for code, name in _decode_vocab(move_keys, move_vals).items()
    }
    role_keys = static.get("core_injection_role_vocab_keys")
    role_vals = static.get("core_injection_role_vocab_vals")
    role_by_name = (
        {name: code for code, name in _decode_vocab(role_keys, role_vals).items()}
        if role_keys is not None and role_vals is not None
        else {}
    )

    event_mask = arrays["event_flag"] != 0
    move_types = arrays["move_type"]
    categories = np.full(n, _TIMING_PRINT, dtype=np.uint8)

    travel_codes = [
        move_by_name[name] for name in ("TRAVEL", "TRAVEL_FIT")
        if name in move_by_name
    ]
    if travel_codes:
        categories[np.isin(move_types, travel_codes)] = _TIMING_TRAVEL

    print_code = move_by_name.get("PRINT")
    non_ev_idx = np.flatnonzero(~event_mask)
    if print_code is not None and len(non_ev_idx):
        pose_keys = (
            _HIGH_PRECISION_POSE_FIELDS
            if _has_high_precision(arrays)
            else ("x", "y", "z", "a", "b", "c")
        )
        mt_ne = move_types[non_ev_idx]
        if "src_line" in arrays:
            pid_ne = arrays["path_id"][non_ev_idx]
            src_ne = arrays["src_line"][non_ev_idx]
            split = np.zeros(len(non_ev_idx), dtype=bool)
            split[0] = True
            if len(non_ev_idx) > 1:
                split[1:] = (
                    (np.diff(non_ev_idx) > 1)
                    | (mt_ne[1:] != mt_ne[:-1])
                    | (pid_ne[1:] != pid_ne[:-1])
                    | (src_ne[1:] != src_ne[:-1])
                )
            starts = np.flatnonzero(split)
            ends = np.empty_like(starts)
            ends[:-1] = starts[1:]
            ends[-1] = len(non_ev_idx)
            for s, e in zip(starts, ends):
                if mt_ne[s] != print_code:
                    continue
                if s == 0 and e - s <= 1:
                    continue
                src_bytes = bytes(src_ne[s]).split(b"\x00", 1)[0]
                if b"-" in src_bytes[1:]:
                    continue
                row_start = int(non_ev_idx[s])
                row_end = int(non_ev_idx[e - 1]) + 1
                ref_row = int(non_ev_idx[s - 1]) if s > 0 else row_start
                stationary = True
                for key in pose_keys:
                    col = arrays[key]
                    if not np.all(
                        np.abs(col[row_start:row_end] - col[ref_row]) <= 1e-6
                    ):
                        stationary = False
                        break
                if stationary:
                    categories[row_start:row_end] = _TIMING_WAIT
        else:
            same_prev = np.zeros(len(non_ev_idx), dtype=bool)
            if len(non_ev_idx) > 1:
                same_prev[1:] = True
                for key in pose_keys:
                    col = arrays[key][non_ev_idx]
                    same_prev[1:] &= np.abs(np.diff(col)) <= 1e-6
            same_next = np.zeros(len(non_ev_idx), dtype=bool)
            same_next[:-1] = same_prev[1:]
            next_is_print = np.zeros(len(non_ev_idx), dtype=bool)
            next_is_print[:-1] = mt_ne[1:] == print_code
            is_wait_ne = (
                (mt_ne == print_code)
                & same_prev
                & (same_next | ~next_is_print)
            )
            categories[non_ev_idx[is_wait_ne]] = _TIMING_WAIT

    roles_arr = arrays.get("core_injection_role")
    block_ids = arrays.get("core_injection_block_id")
    if roles_arr is not None and role_by_name:
        for role_name in ("resin_layer_end_retract", "resin_layer_start_prime"):
            role_code = role_by_name.get(role_name)
            if role_code is not None:
                categories[(~event_mask) & (roles_arr == role_code)] = _TIMING_WAIT

        cut_event_code = role_by_name.get("cut_event")
        cut_action_code = role_by_name.get("cut_action")
        cut_post_code = role_by_name.get("cut_post")
        if cut_action_code is not None:
            cut_src_by_bid: dict[int, Any] = {}
            if (
                cut_event_code is not None
                and block_ids is not None
                and "src_line" in arrays
            ):
                for ev_i in np.flatnonzero(
                    (roles_arr == cut_event_code) & (block_ids >= 0)
                ):
                    cut_src_by_bid[int(block_ids[ev_i])] = arrays["src_line"][ev_i]
            action_idx = np.flatnonzero((~event_mask) & (roles_arr == cut_action_code))
            last_action_by_bid: dict[int, int] = {}
            if len(action_idx):
                if block_ids is not None and cut_src_by_bid and "src_line" in arrays:
                    action_bids = block_ids[action_idx]
                    action_srcs = arrays["src_line"][action_idx]
                    for b_val in np.unique(action_bids):
                        b_int = int(b_val)
                        sel = action_bids == b_int
                        if b_int in cut_src_by_bid:
                            sel = sel & (action_srcs == cut_src_by_bid[b_int])
                        chosen = action_idx[sel]
                        if len(chosen):
                            categories[chosen] = _TIMING_CUT
                            if b_int >= 0:
                                last_action_by_bid[b_int] = int(chosen[-1])
                else:
                    categories[action_idx] = _TIMING_CUT
                    if block_ids is not None:
                        action_bids = block_ids[action_idx]
                        for b_val in np.unique(action_bids[action_bids >= 0]):
                            b_int = int(b_val)
                            chosen = action_idx[action_bids == b_int]
                            if len(chosen):
                                last_action_by_bid[b_int] = int(chosen[-1])
            if (
                cut_post_code is not None
                and block_ids is not None
                and last_action_by_bid
            ):
                post_idx = np.flatnonzero(
                    (~event_mask)
                    & (roles_arr == cut_post_code)
                    & (block_ids >= 0)
                )
                if len(post_idx):
                    post_bids = block_ids[post_idx]
                    for b_val in np.unique(post_bids):
                        b_int = int(b_val)
                        last_act = last_action_by_bid.get(b_int)
                        if last_act is None:
                            continue
                        chosen = post_idx[
                            (post_bids == b_int) & (post_idx < last_act)
                        ]
                        if len(chosen):
                            categories[chosen] = _TIMING_CUT

    categories[event_mask] = _TIMING_EVENT
    return categories


def _write_timing(
    path: Path, arrays: dict[str, np.ndarray],
    static: dict[str, np.ndarray], dt: float,
) -> None:
    event_mask = arrays["event_flag"] != 0
    payload = {
        "format": "rsi_print_timing", "version": 1, "sample_period_s": float(dt),
        "total_planned_time_s": float(arrays["planned_time_s"][-1]) if len(arrays["seq"]) else 0.0,
        "trajectory_rows": int(np.count_nonzero(~event_mask)),
        "event_rows_ignored": int(np.count_nonzero(event_mask)),
    }
    timing_categories = (
        arrays["timing_category"]
        if "timing_category" in arrays
        else _infer_timing_categories(arrays, static)
    )
    if timing_categories is not None:
        category_rows = timing_categories[~event_mask]
        durations = np.bincount(
            category_rows[1:].astype(np.int64, copy=False),
            minlength=_TIMING_EVENT + 1,
        ) * float(dt)
        event_counts = _event_counts(arrays, static)
        manifest = _json_manifest(static["core_injection_manifest"])
        cut_params = manifest.get("base_parameters", {})
        injected_retract_delay_s = max(
            0.0, float(cut_params.get("cut_retract_delay_s", 0.5)))
        injected_travel_delay_s = max(
            0.0, float(cut_params.get("cut_travel_delay_s", 1.0)))
        cut_count = int(event_counts.get("cut", 0))
        cut_sync_waits = _cut_sync_waits(arrays, static, _CUT_FIRMWARE_TIME_S)
        payload.update({
            "version": 3,
            "trajectory_time_breakdown_s": {
                "print": float(durations[_TIMING_PRINT]),
                "travel": float(durations[_TIMING_TRAVEL]),
                "wait": float(durations[_TIMING_WAIT]),
                "cut": float(durations[_TIMING_CUT]),
            },
            "event_counts": event_counts,
            "planned_print_motion_time_s": float(durations[_TIMING_PRINT]),
            "planned_travel_time_s": float(durations[_TIMING_TRAVEL]),
            "planned_wait_time_s": float(durations[_TIMING_WAIT]),
            "planned_cut_time_s": float(durations[_TIMING_CUT]),
            "cut_sync_trigger_seqs": [
                item["trigger_seq"] for item in cut_sync_waits
            ],
            "cut_sync_waits_s": [
                item["planned_wait_s"] for item in cut_sync_waits
            ],
            "planned_cut_blocking_wait_time_s": sum(
                item["planned_wait_s"] for item in cut_sync_waits
            ),
            "planned_cut_overlap_time_s": sum(
                min(_CUT_FIRMWARE_TIME_S, item["overlap_s"])
                for item in cut_sync_waits
            ),
            "cut_retract_delay_s": injected_retract_delay_s,
            "cut_travel_delay_s": injected_travel_delay_s,
            "planned_cut_delay_time_s": (
                (injected_retract_delay_s + injected_travel_delay_s) * cut_count
            ),
            # Firmware physical CUT duration per event (K1 7s + dual MOS
            # 2.3s + K2 ~2s). Only the residual after the lift is blocking.
            "cut_firmware_time_s": _CUT_FIRMWARE_TIME_S,
            "planned_cut_firmware_time_s": (
                _CUT_FIRMWARE_TIME_S * cut_count
            ),
            # Legacy fields: report the firmware execution time so the
            # upper-computer estimate matches the anchored-delay model.
            "cut_injected_wait_s": _CUT_FIRMWARE_TIME_S,
            "planned_cut_injected_wait_time_s": (
                _CUT_FIRMWARE_TIME_S * cut_count
            ),
            "planned_cut_count": cut_count,
            "planned_tool_change_count": int(
                event_counts.get("tool_change_cf", 0)
                + event_counts.get("tool_change_resin", 0)
            ),
            "planned_unquantified_event_count": int(sum(
                event_counts.get(name, 0)
                for name in (
                    "heat_cf", "heat_resin",
                )
            )),
        })
    target = _timing_sidecar(path)
    fd, raw = tempfile.mkstemp(prefix=f".{target.name}.", suffix=".tmp", dir=target.parent)
    Path(raw).unlink(missing_ok=True)
    temp = Path(raw)
    try:
        temp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)


def _event_counts(
    arrays: dict[str, np.ndarray], static: dict[str, np.ndarray],
) -> dict[str, int]:
    keys = static.get("event_type_vocab_keys")
    values = static.get("event_type_vocab_vals")
    if keys is None or values is None:
        return {}
    vocab = _decode_vocab(keys, values)
    counts = {}
    for code in arrays["event_type"][arrays["event_flag"] != 0]:
        name = vocab.get(int(code), "")
        if name:
            counts[name] = counts.get(name, 0) + 1
    return counts


def _estimate_injected_rows(
    arrays, manifest, *, tool_changed, resin_changed, delta_resin,
    safe, lift, retract_delay, travel_delay, new_offset, feed, dt, roles,
    retract_ratio=None,
):
    estimated = int(len(arrays["seq"]))
    blocks = manifest.get("blocks", [])
    if resin_changed:
        resin_rows = int(math.ceil(
            max(abs(float(delta_resin)), 0.0) / max(feed * dt, 1e-9)
        ))
        estimated += resin_rows * 4
    if tool_changed:
        tool_blocks = sum(block.get("kind") == "tool_change" for block in blocks)
        travel_mm = RESIN_WIPE_MM + max(float(safe), 0.0) + float(
            np.linalg.norm(np.asarray(new_offset, dtype=float))
        )
        tool_rows = int(math.ceil(max(travel_mm / max(feed * dt, 1e-9), 1.0) * 4.0))
        estimated += tool_blocks * tool_rows
    base_parameters = manifest.get("base_parameters", {})
    base_retract_ratio = float(base_parameters.get("cut_retract_ratio", 1.0))
    effective_retract_ratio = (
        base_retract_ratio if retract_ratio is None else float(retract_ratio)
    )
    if (
        lift != float(base_parameters.get("cut_lift_mm", 20.0))
        or effective_retract_ratio != base_retract_ratio
        or retract_delay != float(base_parameters.get("cut_retract_delay_s", 0.5))
        or travel_delay != float(base_parameters.get("cut_travel_delay_s", 1.0))
    ):
        phase_s = (
            (1.0 + max(effective_retract_ratio, 0.0)) * max(float(lift), 0.0) / max(feed, 1e-9)
            + max(float(retract_delay), 0.0)
            + max(float(travel_delay), 0.0)
        )
        cut_rows = int(math.ceil(max(phase_s, dt) / dt))
        credited_blocks = set()
        for block in blocks:
            if block.get("kind") != "cut":
                continue
            bid = int(block["id"])
            replaced_action_rows = 0
            if bid not in credited_blocks and "src_line" in arrays:
                indices = np.flatnonzero(arrays["core_injection_block_id"] == bid)
                block_roles = arrays["core_injection_role"][indices]
                events = indices[block_roles == _code(roles, "cut_event")]
                if len(events) == 1:
                    # _rebuild_cut replaces these non-event action rows. Rows
                    # before the CUT and tail rows from other source commands
                    # are retained, so they must never receive budget credit.
                    cut_line = str(int(block.get("source_line", -1))).encode("ascii")
                    replaced_action_rows = int(np.count_nonzero(
                        (indices > events[0])
                        & (block_roles == _code(roles, "cut_action"))
                        & (arrays["event_flag"][indices] == 0)
                        & (arrays["src_line"][indices] == cut_line)
                    ))
                credited_blocks.add(bid)
            # Keep the input footprint and all existing motion/connector rows
            # as headroom. A shrinking block cannot fund growth in another
            # block; _replace also checks the actual size before concatenation.
            estimated += max(0, cut_rows - replaced_action_rows)
    return estimated


def inject_npz(input_path: str | Path, output_path: str | Path | None = None, *,
               params: LocalInjectionParams | None = None,
               tool_offset: tuple[float, float, float] | None = None,
               resin_z_print_compensation_mm: float | None = None,
               tool_change_safe_lift_mm: float | None = None,
               cut_lift_mm: float | None = None,
               cut_retract_ratio: float | None = None,
               cut_retract_delay_s: float | None = None,
               cut_travel_delay_s: float | None = None,
               resin_layer_end_retract_mm: float | None = None,
               resin_layer_start_prime_mm: float | None = None,
               storage_mode: str = "auto") -> dict[str, Any]:
    """Inject identically with RAM or temporary disk-backed column storage.

    ``auto`` selects disk storage by uncompressed size before loading arrays,
    or spills to disk if the estimated rebuilt arrays exceed the RAM budget.
    ``memory`` retains the original 4M-row protection; ``disk`` is useful for
    constrained machines and deterministic equivalence tests. No mode changes
    the sampler, trajectory construction, NPZ schema or final safety checks.
    """
    if storage_mode not in ("auto", "memory", "disk"):
        raise ValueError("storage_mode must be auto, memory or disk")
    files = _part_files(Path(input_path).expanduser())
    size = _storage.uncompressed_bytes(files)
    effective_params = params or LocalInjectionParams(
        tool_offset=tool_offset,
        resin_z_print_compensation_mm=resin_z_print_compensation_mm,
        tool_change_safe_lift_mm=tool_change_safe_lift_mm,
        cut_lift_mm=cut_lift_mm,
        cut_retract_ratio=cut_retract_ratio,
        cut_retract_delay_s=cut_retract_delay_s,
        cut_travel_delay_s=cut_travel_delay_s,
        resin_layer_end_retract_mm=resin_layer_end_retract_mm,
        resin_layer_start_prime_mm=resin_layer_start_prime_mm,
    )
    if storage_mode == "memory":
        return _inject_npz(input_path, output_path, params=effective_params)
    with _storage.NpzWorkspace() as workspace:
        read_from_disk = storage_mode == "disk" or size > _storage.IN_MEMORY_BYTES
        if read_from_disk:
            workspace.check_space(size * 3)
        return _inject_npz(
            input_path, output_path, params=effective_params,
            workspace=workspace, read_from_disk=read_from_disk,
        )


def _inject_npz(input_path: str | Path, output_path: str | Path | None = None, *,
               params: LocalInjectionParams | None = None,
               tool_offset: tuple[float, float, float] | None = None,
               resin_z_print_compensation_mm: float | None = None,
               tool_change_safe_lift_mm: float | None = None,
               cut_lift_mm: float | None = None,
               cut_retract_ratio: float | None = None,
               cut_retract_delay_s: float | None = None,
               cut_travel_delay_s: float | None = None,
               resin_layer_end_retract_mm: float | None = None,
               resin_layer_start_prime_mm: float | None = None,
               workspace=None, read_from_disk=True) -> dict[str, Any]:
    files = _part_files(Path(input_path).expanduser())
    arrays, static, key_order = _read_parts(files, workspace if read_from_disk else None)
    _sync_public_pose(arrays)
    _finite_and_lengths(arrays)
    manifest = _json_manifest(static["core_injection_manifest"])
    source_manifest_format = manifest["format"]
    _ensure_role_vocab(static, "tool_change_bridge", 9)
    event_names = _decode_vocab(static["event_type_vocab_keys"], static["event_type_vocab_vals"])
    if "extrude_sync" not in event_names.values():
        static["event_type_vocab_keys"] = np.append(static["event_type_vocab_keys"], np.asarray([b"extrude_sync"], dtype=static["event_type_vocab_keys"].dtype))
        static["event_type_vocab_vals"] = np.append(static["event_type_vocab_vals"], np.asarray([max(event_names) + 1], dtype=static["event_type_vocab_vals"].dtype))
    overrides = (params or LocalInjectionParams(
        tool_offset=tool_offset,
        resin_z_print_compensation_mm=resin_z_print_compensation_mm,
        tool_change_safe_lift_mm=tool_change_safe_lift_mm,
        cut_lift_mm=cut_lift_mm,
        cut_retract_ratio=cut_retract_ratio,
        cut_retract_delay_s=cut_retract_delay_s,
        cut_travel_delay_s=cut_travel_delay_s,
        resin_layer_end_retract_mm=resin_layer_end_retract_mm,
        resin_layer_start_prime_mm=resin_layer_start_prime_mm,
    )).as_overrides()
    if not overrides:
        raise ValueError("at least one local injection parameter is required")
    roles = _decode_vocab(
        static["core_injection_role_vocab_keys"],
        static["core_injection_role_vocab_vals"],
    )
    move_types = _decode_vocab(
        static["move_type_vocab_keys"], static["move_type_vocab_vals"]
    )
    wipe_migrations = _plan_resin_wipe_migrations(arrays, manifest, roles, move_types)
    extrusion_plans = _resin_extrusion_plans(
        arrays, manifest, roles, overrides, float(manifest.get("sample_period_s", 0.004)),
    )
    base = manifest.get("base_parameters", {})
    current_offset = np.asarray(base.get("tool_offset", [0.0, 0.0, 0.0]), dtype=float)
    new_offset = np.asarray(overrides.get("tool_offset", current_offset), dtype=float)
    current_resin = float(base.get("resin_z_print_compensation_mm", 0.0))
    new_resin = float(overrides.get("resin_z_print_compensation_mm", current_resin))
    safe = float(overrides.get("tool_change_safe_lift_mm", base.get("tool_change_safe_lift_mm", 20.0)))
    lift = float(overrides.get("cut_lift_mm", base.get("cut_lift_mm", 20.0)))
    dt = float(manifest.get("sample_period_s", 0.004))
    feed = float(base.get("default_feed_mm_s", 10.0))
    if dt <= 0 or feed <= 0:
        raise ValueError("manifest sample_period_s/default_feed_mm_s must be positive")
    if not math.isclose(dt, 0.004, rel_tol=0.0, abs_tol=1e-12):
        raise ValueError("local injection requires a fixed 4 ms RSI period (sample_period_s=0.004)")

    # A Core NPZ already contains the canonical synthetic CUT/tool-change
    # sequence. Rebuild a block only when its effective parameter changes;
    # passing the same UI value must preserve the Core rows byte-for-byte in
    # their ordering, timing, reset count, and E phases.
    base_safe = float(base.get("tool_change_safe_lift_mm", 20.0))
    base_lift = float(base.get("cut_lift_mm", 20.0))
    base_retract_ratio = float(base.get("cut_retract_ratio", 1.0))
    base_retract_delay = float(base.get("cut_retract_delay_s", 0.5))
    base_travel_delay = float(base.get("cut_travel_delay_s", 1.0))
    retract_ratio = float(overrides.get("cut_retract_ratio", base_retract_ratio))
    retract_delay = float(overrides.get("cut_retract_delay_s", base_retract_delay))
    travel_delay = float(overrides.get("cut_travel_delay_s", base_travel_delay))
    tool_offset_changed = not np.allclose(new_offset, current_offset, rtol=0.0, atol=1e-9)
    resin_changed = abs(new_resin - current_resin) > 1e-9
    safe_changed = (
        "tool_change_safe_lift_mm" in overrides
        and abs(safe - base_safe) > 1e-9
    )
    cut_lift_changed = (
        "cut_lift_mm" in overrides and abs(lift - base_lift) > 1e-9
    )
    cut_changed = (
        cut_lift_changed
        or (
            "cut_retract_ratio" in overrides
            and abs(retract_ratio - base_retract_ratio) > 1e-9
        )
        or (
            "cut_retract_delay_s" in overrides
            and abs(retract_delay - base_retract_delay) > 1e-9
        )
        or (
            "cut_travel_delay_s" in overrides
            and abs(travel_delay - base_travel_delay) > 1e-9
        )
    )
    cut_changed = cut_changed or base.get("cut_sync_version") != 1
    estimated_rows = _estimate_injected_rows(
        arrays, manifest,
        tool_changed=tool_offset_changed or safe_changed or cut_lift_changed or bool(wipe_migrations),
        resin_changed=resin_changed, delta_resin=new_resin - current_resin,
        safe=safe, lift=lift, retract_ratio=retract_ratio,
        retract_delay=retract_delay, travel_delay=travel_delay,
        new_offset=new_offset, feed=feed, dt=dt, roles=roles,
    )
    estimated_rows += sum(max(0, count - (end - start + 1))
                          for _, start, end, _, _, _, count in extrusion_plans)
    row_bytes = sum(value.dtype.itemsize for value in arrays.values())
    if workspace is not None and not isinstance(arrays, _storage.DiskArrays) and (
        estimated_rows > _MAX_ESTIMATED_ROWS
        or estimated_rows * row_bytes > _storage.IN_MEMORY_BYTES
    ):
        workspace.check_space(estimated_rows * row_bytes * 3)
        memory_arrays = arrays
        arrays = _storage.DiskArrays(workspace)
        for key in list(memory_arrays):
            arrays[key] = memory_arrays.pop(key)
    if isinstance(arrays, _storage.DiskArrays):
        arrays.check_size(estimated_rows)
    elif estimated_rows > _MAX_ESTIMATED_ROWS:
        raise ValueError(
            "local injection exceeds the safe in-memory row budget: "
            f"estimated {estimated_rows:,} rows > {_MAX_ESTIMATED_ROWS:,}; "
            "use Core full export for this parameter magnitude"
        )
    _rebuild_resin_extrusion(arrays, static, roles, extrusion_plans, dt)
    inserted_resin_path_id = False
    if resin_changed:
        inserted_resin_path_id = _rebuild_resin(
            arrays, manifest, roles, move_types, new_resin, current_resin, dt, feed,
            event_vocab=event_names,
        )
    _apply_global_transforms(
        arrays,
        manifest,
        roles,
        move_types,
        current_offset,
        new_offset,
        new_resin - current_resin,
        legacy_fixed_offset=(
            source_manifest_format == _INJECTION_FORMAT_V1
            and bool(np.any(np.abs(current_offset) > 1e-9))
        ),
    )
    # A CUT can alter the predecessor pose of a later tool change.
    # Rebuild CUT first, then rebuild tool-change pre/bridge rows from that
    # final pose, matching direct Core full-export ordering.
    for block in manifest.get("blocks", []):
        if block.get("kind") == "cut" and cut_changed:
            _rebuild_cut(
                arrays, static, manifest, roles, move_types, block,
                lift, retract_ratio, retract_delay, travel_delay, dt, feed,
            )
    for block in manifest.get("blocks", []):
        if block.get("kind") == "tool_change" and (
            tool_offset_changed or safe_changed or cut_lift_changed
            or int(block["id"]) in wipe_migrations
        ):
            event_vocab = _decode_vocab(static["event_type_vocab_keys"], static["event_type_vocab_vals"])
            _rebuild_tool(
                arrays, manifest, roles, move_types, block, new_offset, safe, dt, feed,
                legacy_tail_reset_code=(
                    _code(event_vocab, "extrude_reset")
                    if int(block["id"]) in wipe_migrations else None
                ),
                new_resin=new_resin,
            )
    _reassign_path_ids(
        arrays, roles, move_types, current_resin, new_resin,
        inserted_new_path_id=inserted_resin_path_id,
    )
    _repair(arrays, dt)
    manifest["base_parameters"] = dict(base)
    manifest["base_parameters"].update(overrides)
    manifest["base_parameters"].update(
        cut_retract_ratio=retract_ratio,
        cut_retract_delay_s=retract_delay,
        cut_travel_delay_s=travel_delay, cut_sync_version=1)
    manifest["overrideable_parameters"] = list(dict.fromkeys(
        manifest.get("overrideable_parameters", []) + ["cut_retract_ratio"]
    ))
    for block in manifest.get("blocks", []):
        if block.get("kind") == "cut":
            block["injectable_parameters"] = list(dict.fromkeys(
                block.get("injectable_parameters", [])
                + ["cut_retract_ratio", "cut_retract_delay_s", "cut_travel_delay_s"]
            ))
    injected_at = datetime.now(timezone.utc).isoformat()
    calibration_id = _calibration_id(new_offset, new_resin)
    manifest.update({
        "format": _INJECTION_FORMAT_V2,
        "schema_version": 2,
        "offset_kind": _OFFSET_KIND,
        "offset_frame": _OFFSET_FRAME,
        "abc_convention": _ABC_CONVENTION,
        "abc_semantics": _ABC_SEMANTICS,
        "offset_application": _OFFSET_APPLICATION,
        "injection_state": "machine_ready",
        "calibration_id": calibration_id,
        "injected_at": injected_at,
    })
    static["core_injection_manifest"] = np.array(
        json.dumps(manifest, ensure_ascii=False, separators=(",", ":"))
    )
    output = (
        Path(output_path).expanduser()
        if output_path is not None else Path(input_path).expanduser()
    )
    parts = _output_parts(output, len(files))
    sizes = []
    for path in files:
        with np.load(path, allow_pickle=False) as data:
            sizes.append(len(data["seq"]))
    if len(sizes) == 1:
        # A local block may add/remove rows even when the source is one
        # chunk; never truncate the rebuilt tail to the source length.
        sizes = [len(arrays["seq"])]
    elif len(sizes) > 1:
        sizes[-1] = len(arrays["seq"]) - sum(sizes[:-1])
        if sizes[-1] <= 0:
            sizes = []
            remain = len(arrays["seq"])
            while remain:
                size = min(100000, remain)
                sizes.append(size)
                remain -= size
            parts = _output_parts(output, len(sizes))
    _atomic_write(parts, arrays, static, sizes, key_order)
    _write_timing(output, arrays, static, dt)
    offset_sidecar = _write_offset_metadata(output, manifest)
    return {
        "input_parts": len(files),
        "output_parts": len(parts),
        "rows": len(arrays["seq"]),
        "output_path": str(output),
        "delta_tool_offset": [float(v) for v in new_offset - current_offset],
        "delta_resin_z_mm": float(new_resin - current_resin),
        "injection_state": "machine_ready",
        "calibration_id": calibration_id,
        "offset_sidecar": str(offset_sidecar),
    }
