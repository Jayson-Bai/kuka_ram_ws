"""Estimate nominal per-tool baseline extrusion parameters from a Runtime NPZ."""

from dataclasses import dataclass
import json
from pathlib import Path
import re
from typing import Dict, List, Optional

import numpy as np


DEFAULT_DT_S = 0.004
DEFAULT_MAX_V_FIBER_MM_S = 17.0
DEFAULT_RESIN_MAX_V_RATIO = 1.7
# Equivalent to fiber 17.0 mm/s at rho=1.0 (~1731 sps @ 101.86 steps/mm < 1800 sps ceiling).
MAX_SAFE_FEED_E_MM_S = 17.0

_PRINT_MOVE_TYPES = (1, 3)  # PRINT, PRINT_FIT
_MIN_STEP_DIST_MM = 1e-4
_MIN_POS_DE_MM = 1e-6
_MAX_SINGLE_TICK_DE_MM = 5.0
_MIN_INTERIOR_SAMPLES = 50
_CRUISE_SPEED_FRACTION = 0.85

AUTO_BASELINE_PARAM_KEYS = (
    "uniform_rate_tool1_mm_per_s",
    "uniform_rate_tool2_mm_per_s",
    "speed_adaptive_rho_tool1",
    "speed_adaptive_rho_tool2",
    "speed_adaptive_max_v_tool2_mm_s",
)


@dataclass(frozen=True)
class ToolBaselineStats:
    """Nominal cruise motion and extrusion statistics for one extruder channel."""

    tool_id: int
    v_nom_mm_s: float
    rho_mm_per_mm: float
    rate_mm_per_s: float
    sample_count: int
    layer_scope: str


@dataclass(frozen=True)
class BaselineNpzEstimate:
    """Baseline parameter recommendations derived from an NPZ trajectory."""

    resolved_files: tuple
    dt_s: float
    fiber: Optional[ToolBaselineStats]
    resin: Optional[ToolBaselineStats]
    recommended_max_v_tool2_mm_s: Optional[float]

    def to_launch_params(self) -> Dict[str, str]:
        """Format estimated values as float-typed launch argument strings."""
        params: Dict[str, str] = {}
        if self.fiber is not None:
            params["uniform_rate_tool1_mm_per_s"] = _fmt_float(
                self.fiber.rate_mm_per_s, digits=3
            )
            params["speed_adaptive_rho_tool1"] = _fmt_float(
                self.fiber.rho_mm_per_mm, digits=4
            )
        if self.resin is not None:
            params["uniform_rate_tool2_mm_per_s"] = _fmt_float(
                self.resin.rate_mm_per_s, digits=3
            )
            params["speed_adaptive_rho_tool2"] = _fmt_float(
                self.resin.rho_mm_per_mm, digits=4
            )
        if self.recommended_max_v_tool2_mm_s is not None:
            params["speed_adaptive_max_v_tool2_mm_s"] = _fmt_float(
                self.recommended_max_v_tool2_mm_s, digits=1
            )
        return params


def _fmt_float(value: float, digits: int = 3) -> str:
    """Format a finite float always keeping a decimal point for ROS 2 YAML parsing."""
    rounded = round(float(value), digits)
    text = f"{rounded:.{digits}f}".rstrip("0")
    if text.endswith("."):
        text += "0"
    if text == "-0.0":
        return "0.0"
    return text


def resolve_npz_part_files(npz_launch_path: str) -> List[Path]:
    """Resolve single flat NPZ or ordered sibling ``_part*.npz`` chunk files."""
    if not npz_launch_path:
        return []
    raw = Path(str(npz_launch_path)).expanduser()
    if raw.is_dir():
        parts = _sorted_part_files(raw, raw.name)
        if parts:
            return parts
        single = raw / f"{raw.name}.npz"
        if single.is_file():
            return [single]
        candidates = sorted(raw.glob("*_part*.npz"), key=_part_sort_key)
        if candidates:
            return candidates
        return []

    if raw.suffix.lower() != ".npz":
        return []
    stem = re.sub(r"_part\d+$", "", raw.stem)
    base = raw.with_name(stem + ".npz")
    if base.is_file():
        return [base]
    parts = _sorted_part_files(raw.parent, stem)
    if parts:
        return parts
    if raw.is_file():
        return [raw]
    subdir = raw.parent / stem
    if subdir.is_dir():
        sub_parts = _sorted_part_files(subdir, stem)
        if sub_parts:
            return sub_parts
    return []


def _part_sort_key(path: Path):
    match = re.search(r"_part(\d+)$", path.stem)
    if match:
        return (0, int(match.group(1)), path.name)
    return (1, 0, path.name)


def _sorted_part_files(directory: Path, stem: str) -> List[Path]:
    if not directory.is_dir():
        return []
    pattern = re.compile(rf"^{re.escape(stem)}_part\d+$")
    matches = [
        item for item in directory.glob(f"{stem}_part*.npz")
        if item.is_file() and pattern.match(item.stem)
    ]
    matches.sort(key=_part_sort_key)
    return matches


def compute_safe_resin_max_v(v_nom_mm_s: float, rho_tool2: float) -> float:
    """Compute resin speed clamp matching 1.7x cruise while staying below 1800 sps."""
    desired = max(DEFAULT_MAX_V_FIBER_MM_S, DEFAULT_RESIN_MAX_V_RATIO * float(v_nom_mm_s))
    if np.isfinite(rho_tool2) and rho_tool2 > 0.0:
        stepper_ceiling = MAX_SAFE_FEED_E_MM_S / float(rho_tool2)
        if stepper_ceiling >= DEFAULT_MAX_V_FIBER_MM_S:
            desired = min(desired, stepper_ceiling)
    return round(float(desired), 1)


def _select_layer_subset(
    layers: np.ndarray,
    prefer_interior: bool,
) -> tuple:
    if layers.size == 0 or not prefer_interior:
        return np.ones(layers.shape, dtype=bool), "all"
    unique_layers = np.unique(layers)
    if unique_layers.size >= 3:
        lo, hi = unique_layers[0], unique_layers[-1]
        interior = (layers > lo) & (layers < hi)
        if int(np.count_nonzero(interior)) >= _MIN_INTERIOR_SAMPLES:
            return interior, f"L{int(lo)+1}..L{int(hi)-1}"
    if unique_layers.size >= 2:
        lo = unique_layers[0]
        upper = layers > lo
        if int(np.count_nonzero(upper)) >= _MIN_INTERIOR_SAMPLES:
            return upper, f"L{int(lo)+1}..L{int(unique_layers[-1])}"
    return np.ones(layers.shape, dtype=bool), "all"


def _summarize_tool(
    tool_id: int,
    ds_list: List[np.ndarray],
    de_list: List[np.ndarray],
    dt_list: List[np.ndarray],
    layer_list: List[np.ndarray],
    prefer_interior: bool,
) -> Optional[ToolBaselineStats]:
    if not ds_list:
        return None
    ds = np.concatenate(ds_list)
    de = np.concatenate(de_list)
    dt = np.concatenate(dt_list)
    layers = np.concatenate(layer_list)
    if ds.size == 0:
        return None

    scope_mask, scope_label = _select_layer_subset(layers, prefer_interior)
    ds = ds[scope_mask]
    de = de[scope_mask]
    dt = dt[scope_mask]

    v = ds / dt
    r = de / ds
    ve = de / dt
    finite = np.isfinite(v) & np.isfinite(r) & np.isfinite(ve) & (v > 0.0) & (r > 0.0)
    if not np.any(finite):
        return None
    v = v[finite]
    r = r[finite]
    ve = ve[finite]

    v_p95 = float(np.percentile(v, 95))
    cruise = v >= (_CRUISE_SPEED_FRACTION * v_p95)
    if int(np.count_nonzero(cruise)) >= 10:
        v_c = v[cruise]
        r_c = r[cruise]
        ve_c = ve[cruise]
    else:
        v_c = v
        r_c = r
        ve_c = ve

    v_nom = float(np.median(v_c))
    rho_nom = float(np.median(r_c))
    rate_nom = float(np.median(ve_c))
    if not (v_nom > 0.0 and rho_nom > 0.0 and rate_nom > 0.0):
        return None
    return ToolBaselineStats(
        tool_id=tool_id,
        v_nom_mm_s=v_nom,
        rho_mm_per_mm=rho_nom,
        rate_mm_per_s=rate_nom,
        sample_count=int(v_c.size),
        layer_scope=scope_label,
    )


def estimate_baseline_params_from_npz(
    npz_launch_path: str,
    default_dt_s: float = DEFAULT_DT_S,
) -> Optional[BaselineNpzEstimate]:
    """Read an exported Runtime NPZ (flat or chunked) and estimate nominal baseline rates."""
    files = resolve_npz_part_files(npz_launch_path)
    if not files:
        return None

    required = ("x", "y", "z", "e", "tool_id", "move_type")
    ds_by_tool: Dict[int, List[np.ndarray]] = {1: [], 2: []}
    de_by_tool: Dict[int, List[np.ndarray]] = {1: [], 2: []}
    dt_by_tool: Dict[int, List[np.ndarray]] = {1: [], 2: []}
    layer_by_tool: Dict[int, List[np.ndarray]] = {1: [], 2: []}
    dt_samples: List[float] = []

    for part_path in files:
        try:
            with np.load(part_path, allow_pickle=False) as data:
                if not all(key in data.files for key in required):
                    continue
                x = np.asarray(data["x"], dtype=np.float64)
                y = np.asarray(data["y"], dtype=np.float64)
                z = np.asarray(data["z"], dtype=np.float64)
                e = np.asarray(data["e"], dtype=np.float64)
                tool_id = np.asarray(data["tool_id"], dtype=np.int32)
                move_type = np.asarray(data["move_type"], dtype=np.int32)
                n = x.size
                if n < 2:
                    continue
                seq = (
                    np.asarray(data["seq"], dtype=np.int64)
                    if "seq" in data.files
                    else np.arange(n, dtype=np.int64)
                )
                event_flag = (
                    np.asarray(data["event_flag"], dtype=np.int32)
                    if "event_flag" in data.files
                    else np.zeros(n, dtype=np.int32)
                )
                layer_index = (
                    np.asarray(data["layer_index"], dtype=np.int64)
                    if "layer_index" in data.files
                    else np.zeros(n, dtype=np.int64)
                )
                dt_part = float(default_dt_s)
                if "core_injection_manifest" in data.files:
                    try:
                        raw_manifest = data["core_injection_manifest"].item()
                        if isinstance(raw_manifest, bytes):
                            raw_manifest = raw_manifest.decode("utf-8", errors="ignore")
                        manifest = json.loads(str(raw_manifest))
                        sp = float(manifest.get("sample_period_s", 0.0))
                        if np.isfinite(sp) and 1e-4 < sp < 0.1:
                            dt_part = sp
                    except Exception:
                        pass
                elif "planned_time_s" in data.files:
                    pt = np.asarray(data["planned_time_s"][:5000], dtype=np.float64)
                    if pt.size >= 20:
                        dpt = np.diff(pt)
                        valid_dt = dpt[np.isfinite(dpt) & (dpt > 1e-4) & (dpt < 0.1)]
                        if valid_dt.size >= 10:
                            dt_part = round(float(np.median(valid_dt)), 4)
                dt_samples.append(dt_part)

                cont = (
                    (np.diff(seq) == 1)
                    & (tool_id[:-1] == tool_id[1:])
                    & (event_flag[:-1] == 0)
                    & (event_flag[1:] == 0)
                    & np.isin(move_type[:-1], _PRINT_MOVE_TYPES)
                    & np.isin(move_type[1:], _PRINT_MOVE_TYPES)
                )
                if not np.any(cont):
                    continue
                idx = np.flatnonzero(cont)
                dx = x[idx + 1] - x[idx]
                dy = y[idx + 1] - y[idx]
                dz = z[idx + 1] - z[idx]
                ds = np.sqrt(dx * dx + dy * dy + dz * dz)
                de = e[idx + 1] - e[idx]
                active = (
                    np.isfinite(ds)
                    & np.isfinite(de)
                    & (ds >= _MIN_STEP_DIST_MM)
                    & (de > _MIN_POS_DE_MM)
                    & (de < _MAX_SINGLE_TICK_DE_MM)
                )
                if not np.any(active):
                    continue
                idx_a = idx[active]
                ds_a = ds[active]
                de_a = de[active]
                tid_a = tool_id[idx_a]
                lay_a = layer_index[idx_a]
                for tid in (1, 2):
                    mtid = tid_a == tid
                    if np.any(mtid):
                        cnt = int(np.count_nonzero(mtid))
                        ds_by_tool[tid].append(ds_a[mtid])
                        de_by_tool[tid].append(de_a[mtid])
                        dt_by_tool[tid].append(np.full(cnt, dt_part, dtype=np.float64))
                        layer_by_tool[tid].append(lay_a[mtid])
        except Exception:
            return None

    fiber = _summarize_tool(
        1, ds_by_tool[1], de_by_tool[1], dt_by_tool[1], layer_by_tool[1],
        prefer_interior=False,
    )
    resin = _summarize_tool(
        2, ds_by_tool[2], de_by_tool[2], dt_by_tool[2], layer_by_tool[2],
        prefer_interior=True,
    )
    if fiber is None and resin is None:
        return None

    rec_max_v_t2 = (
        compute_safe_resin_max_v(resin.v_nom_mm_s, resin.rho_mm_per_mm)
        if resin is not None
        else None
    )
    dt_eff = float(np.median(dt_samples)) if dt_samples else float(default_dt_s)
    return BaselineNpzEstimate(
        resolved_files=tuple(str(p) for p in files),
        dt_s=dt_eff,
        fiber=fiber,
        resin=resin,
        recommended_max_v_tool2_mm_s=rec_max_v_t2,
    )
