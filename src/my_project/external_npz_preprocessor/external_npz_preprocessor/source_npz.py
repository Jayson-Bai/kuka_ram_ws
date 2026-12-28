"""Read external layer/material path NPZ files."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import re
from pathlib import Path
from typing import Any

import numpy as np


_LAYER_KEY_RE = re.compile(r"^layer_(\d{4})_([RF])$")


@dataclass(frozen=True)
class MaterialPath:
    material: str
    order: int
    points: np.ndarray
    # Optional cumulative source E value per XYZ point (from layer_xxxx_{R|F}_E).
    extrusion: np.ndarray | None = None


@dataclass(frozen=True)
class LayerPaths:
    index: int
    resin_paths: list[MaterialPath] = field(default_factory=list)
    fiber_paths: list[MaterialPath] = field(default_factory=list)


@dataclass(frozen=True)
class SourceJob:
    meta: dict[str, Any]
    layers: list[LayerPaths]


def load_source_npz(path: str | Path, default_abc: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> SourceJob:
    """Load the external NPZ source contract.

    Expected keys are ``layer_0000_R`` and ``layer_0000_F``. Each value is a
    numeric 3D array shaped ``path_count x max_points x columns`` with NaN padded
    rows, or a legacy object array of path arrays. Each path must be Nx3 or Nx6
    and is normalized to Nx6 ``[x, y, z, a, b, c]``. Source Z is the trajectory
    geometry and is not overwritten by process layer-height parameters.
    """
    source = Path(path).expanduser()
    if not source.is_file():
        raise FileNotFoundError(str(source))

    with np.load(source, allow_pickle=True) as npz:
        meta = _read_meta(npz)
        layer_map: dict[int, dict[str, list[MaterialPath]]] = {}
        for key in sorted(npz.files):
            match = _LAYER_KEY_RE.match(key)
            if not match:
                continue
            layer_index = int(match.group(1))
            material = match.group(2)
            extrusion_key = f"{key}_E"
            raw_extrusion = npz[extrusion_key] if extrusion_key in npz.files else None
            paths = _read_material_paths(
                npz[key],
                material,
                layer_index,
                default_abc,
                raw_extrusion=raw_extrusion,
            )
            bucket = layer_map.setdefault(layer_index, {"R": [], "F": []})
            bucket[material].extend(paths)

    if not layer_map:
        raise ValueError("source NPZ does not contain any layer_0000_R or layer_0000_F keys")

    layers = [
        LayerPaths(index=idx, resin_paths=values["R"], fiber_paths=values["F"])
        for idx, values in sorted(layer_map.items())
    ]
    return SourceJob(meta=meta, layers=layers)


def _read_meta(npz) -> dict[str, Any]:
    if "meta" not in npz.files:
        return {}
    raw = npz["meta"]
    if raw.shape == ():
        text = str(raw.item())
    else:
        text = str(raw.tolist())
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f"meta must be a JSON string: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("meta JSON must be an object")
    return data


def _read_material_paths(
    raw_paths,
    material: str,
    layer_index: int,
    default_abc: tuple[float, float, float],
    *,
    raw_extrusion=None,
) -> list[MaterialPath]:
    paths: list[MaterialPath] = []
    records = (
        _iter_raw_path_pairs(raw_paths, raw_extrusion)
        if raw_extrusion is not None
        else ((raw_path, None) for raw_path in _iter_raw_paths(raw_paths))
    )
    for order, (raw_path, raw_e) in enumerate(records):
        points = _normalize_points(raw_path, default_abc)
        extrusion = _normalize_extrusion(raw_e, points.shape[0])
        paths.append(
            MaterialPath(
                material=material,
                order=order,
                points=points,
                extrusion=extrusion,
            )
        )
    return paths


def _iter_raw_path_pairs(raw_paths, raw_extrusion):
    """Yield each path paired with its unpadded cumulative E array."""
    paths = np.asarray(raw_paths)
    extrusion = np.asarray(raw_extrusion)
    if paths.dtype == object:
        if extrusion.dtype != object or len(paths) != len(extrusion):
            raise ValueError("legacy object paths and E arrays must have matching path counts")
        for raw_path, raw_e in zip(paths, extrusion):
            path = np.asarray(raw_path)
            e_values = np.asarray(raw_e)
            if path.ndim != 2 or e_values.ndim != 1 or path.shape[0] != e_values.shape[0]:
                raise ValueError("legacy object path and E arrays must have aligned point counts")
            yield path, e_values
        return

    if paths.ndim != 3:
        raise ValueError(
            f"layer material arrays must be a 3D numeric array or legacy object array, got shape {paths.shape}"
        )
    expected_shape = paths.shape[:2]
    if extrusion.ndim != 2 or extrusion.shape != expected_shape:
        raise ValueError(
            f"layer E arrays must be a 2D numeric array shaped {expected_shape}, got shape {extrusion.shape}"
        )

    for raw_path, raw_e in zip(paths, extrusion):
        path = np.asarray(raw_path)
        e_values = np.asarray(raw_e)
        if not np.issubdtype(path.dtype, np.floating):
            raise ValueError("path arrays must use a floating-point dtype")
        valid_rows = ~np.isnan(path).all(axis=1)
        if np.isnan(path[valid_rows]).any():
            raise ValueError("path padding rows must be all-NaN; partial NaN rows are invalid")
        if np.isnan(e_values[valid_rows]).any():
            raise ValueError("path E values must be finite for all valid path points")
        if (~np.isnan(e_values[~valid_rows])).any():
            raise ValueError("path E padding must match path NaN padding rows")
        yield path[valid_rows], e_values[valid_rows]


def _normalize_extrusion(raw_e, point_count: int) -> np.ndarray | None:
    if raw_e is None:
        return None
    values = np.asarray(raw_e, dtype=np.float64)
    if values.ndim != 1 or values.shape[0] != point_count:
        raise ValueError(
            f"path E array must be 1D with length {point_count}, got shape {values.shape}"
        )
    if not np.isfinite(values).all():
        raise ValueError("path E values must be finite")
    if values.shape[0] > 1 and np.any(np.diff(values) < -1e-6):
        raise ValueError("path E profile must be cumulative and non-decreasing")
    return np.array(values, dtype=np.float64, copy=True)


def _iter_raw_paths(raw_paths):
    arr = np.asarray(raw_paths)
    if arr.dtype == object:
        yield from list(raw_paths)
        return
    if arr.ndim != 3:
        raise ValueError(
            f"layer material arrays must be a 3D numeric array or legacy object array, got shape {arr.shape}"
        )
    for raw_path in arr:
        path = np.asarray(raw_path)
        if not np.issubdtype(path.dtype, np.floating):
            raise ValueError("path arrays must use a floating-point dtype")
        valid_rows = ~np.isnan(path).all(axis=1)
        path = path[valid_rows]
        if np.isnan(path).any():
            raise ValueError("path padding rows must be all-NaN; partial NaN rows are invalid")
        yield path


def _normalize_points(raw_path, default_abc: tuple[float, float, float]) -> np.ndarray:
    points = np.asarray(raw_path)
    if not np.issubdtype(points.dtype, np.floating):
        raise ValueError("path arrays must use a floating-point dtype")
    if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] not in (3, 6):
        raise ValueError(
            f"path arrays must be Nx3 or Nx6 with at least 2 rows, got shape {points.shape}"
        )
    if points.shape[1] == 6:
        return np.array(points, dtype=points.dtype, copy=True)
    abc = np.tile(np.asarray(default_abc, dtype=points.dtype), (points.shape[0], 1))
    return np.concatenate((points, abc), axis=1)

