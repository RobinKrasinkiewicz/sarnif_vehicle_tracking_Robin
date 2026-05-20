#!/usr/bin/env python3
"""Analyze turning-varying bag with per-wavelength coverage bounds.

Coverage logic:
- Build full wavelengths from GV-target zero crossings.
- For each wavelength, compute target lateral min/max (in GV local frame).
- Build a wavelength-specific corridor around GV path using [min-90, max+90] offsets.
- Union all wavelength corridors into one analysis mask.
- Compute coverage % as covered_area_in_union / union_area using full UAV path
  (180m x 180m heading-aligned footprints).

Plot logic:
- Pick 4 consecutive wavelengths with strongest amplitude variation.
- Plot GV/UAV/target for that section.
- Shade covered cells (cropped view) and draw curved per-wavelength bounds.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from matplotlib.path import Path as MplPath
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPIC_GV = "/gv/navsat"
TOPIC_UAV = "/path/debug/plane_navsat"
TOPIC_TARGET = "/path/lookahead_navsat"
TOPICS = (TOPIC_GV, TOPIC_UAV, TOPIC_TARGET)

WGS84_A_M = 6_378_137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


@dataclass
class TopicTrack:
    t_ns: np.ndarray
    lat_deg: np.ndarray
    lon_deg: np.ndarray
    alt_m: np.ndarray


@dataclass
class LocalTrack:
    t_ns: np.ndarray
    x_m: np.ndarray
    y_m: np.ndarray


@dataclass
class RelativeSeries:
    t_ns: np.ndarray
    x_rel_m: np.ndarray
    y_rel_m: np.ndarray


@dataclass
class RelativeCrossings:
    t_cross_ns: np.ndarray
    x_error_m: np.ndarray


@dataclass
class WavelengthCorridor:
    t0_ns: float
    t1_ns: float
    lower: np.ndarray
    upper: np.ndarray
    polygon: np.ndarray
    amplitude_m: float


@dataclass
class CoverageResult:
    coverage_percent: float
    covered_cells: int
    corridor_cells: int
    x_grid: np.ndarray
    y_grid: np.ndarray
    covered_mask: np.ndarray
    corridor_mask: np.ndarray


def read_navsat_tracks(bag_dir: Path) -> Dict[str, TopicTrack]:
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {meta.name: meta.type for meta in reader.get_all_topics_and_types()}
    rows: Dict[str, List[Tuple[int, float, float, float]]] = {topic: [] for topic in TOPICS}

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in rows:
            continue
        msg_type = get_message(topic_types[topic])
        msg = deserialize_message(data, msg_type)
        alt_m = float(msg.altitude)
        if not np.isfinite(alt_m):
            alt_m = 0.0
        rows[topic].append((int(t_ns), float(msg.latitude), float(msg.longitude), alt_m))

    out: Dict[str, TopicTrack] = {}
    for topic, r in rows.items():
        if not r:
            raise RuntimeError(f"No messages found on topic {topic}")
        arr = np.asarray(r, dtype=np.float64)
        order = np.argsort(arr[:, 0])
        arr = arr[order]
        out[topic] = TopicTrack(
            t_ns=arr[:, 0].astype(np.int64),
            lat_deg=arr[:, 1],
            lon_deg=arr[:, 2],
            alt_m=arr[:, 3],
        )
    return out


def geodetic_to_ecef(lat_rad: np.ndarray, lon_rad: np.ndarray, h_m: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    sin_lat = np.sin(lat_rad)
    cos_lat = np.cos(lat_rad)
    sin_lon = np.sin(lon_rad)
    cos_lon = np.cos(lon_rad)

    n = WGS84_A_M / np.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + h_m) * cos_lat * cos_lon
    y = (n + h_m) * cos_lat * sin_lon
    z = (n * (1.0 - WGS84_E2) + h_m) * sin_lat
    return x, y, z


def geodetic_to_local_enu(track: TopicTrack, lat0_deg: float, lon0_deg: float, h0_m: float) -> LocalTrack:
    lat = np.deg2rad(track.lat_deg)
    lon = np.deg2rad(track.lon_deg)
    h = track.alt_m

    lat0 = np.deg2rad(lat0_deg)
    lon0 = np.deg2rad(lon0_deg)

    x, y, z = geodetic_to_ecef(lat, lon, h)
    x0, y0, z0 = geodetic_to_ecef(np.asarray([lat0]), np.asarray([lon0]), np.asarray([h0_m]))

    dx = x - x0[0]
    dy = y - y0[0]
    dz = z - z0[0]

    slat = np.sin(lat0)
    clat = np.cos(lat0)
    slon = np.sin(lon0)
    clon = np.cos(lon0)

    east = -slon * dx + clon * dy
    north = -slat * clon * dx - slat * slon * dy + clat * dz

    return LocalTrack(t_ns=track.t_ns, x_m=east, y_m=north)


def interpolate_to_times(src_t_ns: np.ndarray, src_vals: np.ndarray, dst_t_ns: np.ndarray) -> np.ndarray:
    src_t_s = src_t_ns.astype(np.float64) * 1e-9
    dst_t_s = dst_t_ns.astype(np.float64) * 1e-9
    return np.interp(dst_t_s, src_t_s, src_vals)


def compute_track_heading(track: LocalTrack) -> np.ndarray:
    t = track.t_ns.astype(np.float64) * 1e-9
    vx = np.gradient(track.x_m, t, edge_order=1)
    vy = np.gradient(track.y_m, t, edge_order=1)
    return np.unwrap(np.arctan2(vy, vx))


def compute_relative_in_gv_frame(obj: LocalTrack, gv: LocalTrack) -> RelativeSeries:
    gv_heading = compute_track_heading(gv)
    gv_x = interpolate_to_times(gv.t_ns, gv.x_m, obj.t_ns)
    gv_y = interpolate_to_times(gv.t_ns, gv.y_m, obj.t_ns)
    gv_h = interpolate_to_times(gv.t_ns, gv_heading, obj.t_ns)

    dx = obj.x_m - gv_x
    dy = obj.y_m - gv_y

    c = np.cos(gv_h)
    s = np.sin(gv_h)
    x_rel = c * dx + s * dy
    y_rel = -s * dx + c * dy

    return RelativeSeries(t_ns=obj.t_ns, x_rel_m=x_rel, y_rel_m=y_rel)


def find_crossings(rel: RelativeSeries) -> RelativeCrossings:
    t_cross: List[float] = []
    x_cross: List[float] = []

    y = rel.y_rel_m
    x = rel.x_rel_m
    t = rel.t_ns.astype(np.float64)
    eps = 1e-9

    for i in range(len(y) - 1):
        y0, y1 = y[i], y[i + 1]
        crosses = (y0 == 0.0) or (y1 == 0.0) or (y0 * y1 < 0.0)
        if not crosses:
            continue
        dy = y1 - y0
        if abs(dy) < eps:
            continue
        a = -y0 / dy
        if a < 0.0 or a > 1.0:
            continue

        tc = t[i] + a * (t[i + 1] - t[i])
        xc = x[i] + a * (x[i + 1] - x[i])

        if t_cross and abs(tc - t_cross[-1]) < 1e6:
            continue
        t_cross.append(tc)
        x_cross.append(xc)

    return RelativeCrossings(
        t_cross_ns=np.asarray(t_cross, dtype=np.float64),
        x_error_m=np.asarray(x_cross, dtype=np.float64),
    )


def slice_by_time(track: LocalTrack, t0_ns: float, t1_ns: float) -> LocalTrack:
    mask = (track.t_ns.astype(np.float64) >= t0_ns) & (track.t_ns.astype(np.float64) <= t1_ns)
    return LocalTrack(t_ns=track.t_ns[mask], x_m=track.x_m[mask], y_m=track.y_m[mask])


def interp_track_xy(track: LocalTrack, t_ns: float) -> Tuple[float, float]:
    t_s = track.t_ns.astype(np.float64) * 1e-9
    q_s = float(t_ns) * 1e-9
    return float(np.interp(q_s, t_s, track.x_m)), float(np.interp(q_s, t_s, track.y_m))


def slice_with_interpolated_endpoints(track: LocalTrack, t0_ns: float, t1_ns: float) -> LocalTrack:
    core = slice_by_time(track, t0_ns, t1_ns)
    x0, y0 = interp_track_xy(track, t0_ns)
    x1, y1 = interp_track_xy(track, t1_ns)

    t_list: List[float] = [float(t0_ns)]
    x_list: List[float] = [x0]
    y_list: List[float] = [y0]

    if core.t_ns.size > 0:
        t_list.extend(core.t_ns.astype(np.float64).tolist())
        x_list.extend(core.x_m.tolist())
        y_list.extend(core.y_m.tolist())

    t_list.append(float(t1_ns))
    x_list.append(x1)
    y_list.append(y1)

    arr_t = np.asarray(t_list, dtype=np.float64)
    arr_x = np.asarray(x_list, dtype=np.float64)
    arr_y = np.asarray(y_list, dtype=np.float64)
    order = np.argsort(arr_t)
    arr_t = arr_t[order]
    arr_x = arr_x[order]
    arr_y = arr_y[order]

    keep = np.ones(arr_t.size, dtype=bool)
    keep[1:] = np.diff(arr_t) > 1e-6
    return LocalTrack(t_ns=arr_t[keep].astype(np.int64), x_m=arr_x[keep], y_m=arr_y[keep])


def build_offset_boundaries(gv_seg: LocalTrack, lower_offset_m: float, upper_offset_m: float) -> Tuple[np.ndarray, np.ndarray]:
    t = gv_seg.t_ns.astype(np.float64) * 1e-9
    if t.size < 2:
        raise RuntimeError("Not enough GV samples to build boundaries")

    vx = np.gradient(gv_seg.x_m, t, edge_order=1)
    vy = np.gradient(gv_seg.y_m, t, edge_order=1)
    psi = np.arctan2(vy, vx)

    nx_left = -np.sin(psi)
    ny_left = np.cos(psi)

    upper = np.column_stack((gv_seg.x_m + nx_left * upper_offset_m, gv_seg.y_m + ny_left * upper_offset_m))
    lower = np.column_stack((gv_seg.x_m + nx_left * lower_offset_m, gv_seg.y_m + ny_left * lower_offset_m))
    return lower, upper


def infer_offsets_from_corridor(c: WavelengthCorridor, gv: LocalTrack) -> Tuple[float, float]:
    gx, gy = interp_track_xy(gv, float(c.t0_ns))
    p_upper = np.asarray(c.upper[0], dtype=np.float64)
    p_lower = np.asarray(c.lower[0], dtype=np.float64)
    span = p_upper - p_lower
    nrm = np.linalg.norm(span)
    if nrm < 1e-9:
        return -90.0, 90.0
    n_hat = span / nrm
    g = np.asarray([gx, gy], dtype=np.float64)
    m = 0.5 * (p_upper + p_lower)
    avg_off = float(np.dot(m - g, n_hat))
    half_w = 0.5 * float(np.dot(span, n_hat))
    lower_off = avg_off - half_w
    upper_off = avg_off + half_w
    return lower_off, upper_off


def rasterize_polygon_union(
    polygons: List[np.ndarray],
    x_grid: np.ndarray,
    y_grid: np.ndarray,
) -> np.ndarray:
    nx = x_grid.size
    ny = y_grid.size
    mask = np.zeros((ny, nx), dtype=bool)
    xmin = float(x_grid[0])
    ymin = float(y_grid[0])
    res_x = float(x_grid[1] - x_grid[0]) if nx > 1 else 1.0
    res_y = float(y_grid[1] - y_grid[0]) if ny > 1 else 1.0

    for poly in polygons:
        minx = float(np.min(poly[:, 0]))
        maxx = float(np.max(poly[:, 0]))
        miny = float(np.min(poly[:, 1]))
        maxy = float(np.max(poly[:, 1]))

        ix0 = max(0, int(np.floor((minx - xmin) / res_x)))
        ix1 = min(nx - 1, int(np.ceil((maxx - xmin) / res_x)))
        iy0 = max(0, int(np.floor((miny - ymin) / res_y)))
        iy1 = min(ny - 1, int(np.ceil((maxy - ymin) / res_y)))
        if ix1 < ix0 or iy1 < iy0:
            continue

        xs = x_grid[ix0 : ix1 + 1]
        ys = y_grid[iy0 : iy1 + 1]
        xx, yy = np.meshgrid(xs, ys)
        pts = np.column_stack((xx.ravel(), yy.ravel()))
        inside = MplPath(poly).contains_points(pts).reshape(yy.shape)
        mask[iy0 : iy1 + 1, ix0 : ix1 + 1] |= inside
    return mask


def decimate_by_distance(x: np.ndarray, y: np.ndarray, min_step_m: float) -> np.ndarray:
    keep = [0]
    last = 0
    for i in range(1, x.size):
        if np.hypot(x[i] - x[last], y[i] - y[last]) >= min_step_m or i == x.size - 1:
            keep.append(i)
            last = i
    return np.asarray(keep, dtype=np.int64)


def rasterize_uav_footprints(
    uav: LocalTrack,
    t0_ns: float,
    t1_ns: float,
    x_grid: np.ndarray,
    y_grid: np.ndarray,
    footprint_w_m: float = 180.0,
    footprint_h_m: float = 180.0,
    grid_res_m: float = 2.0,
) -> np.ndarray:
    nx = x_grid.size
    ny = y_grid.size
    covered = np.zeros((ny, nx), dtype=bool)

    mask = (uav.t_ns.astype(np.float64) >= t0_ns) & (uav.t_ns.astype(np.float64) <= t1_ns)
    if np.count_nonzero(mask) < 2:
        return covered

    t = uav.t_ns[mask].astype(np.float64) * 1e-9
    x = uav.x_m[mask]
    y = uav.y_m[mask]

    vx = np.gradient(x, t, edge_order=1)
    vy = np.gradient(y, t, edge_order=1)
    speed = np.hypot(vx, vy)
    psi = np.arctan2(vy, vx)
    for i in range(1, psi.size):
        if speed[i] < 1e-3:
            psi[i] = psi[i - 1]

    keep = decimate_by_distance(x, y, min_step_m=max(0.5, 0.5 * grid_res_m))
    x = x[keep]
    y = y[keep]
    psi = psi[keep]

    hw = 0.5 * footprint_w_m
    hh = 0.5 * footprint_h_m
    square_local = np.asarray([[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]], dtype=np.float64)

    xmin = float(x_grid[0])
    ymin = float(y_grid[0])
    res_x = float(x_grid[1] - x_grid[0]) if nx > 1 else 1.0
    res_y = float(y_grid[1] - y_grid[0]) if ny > 1 else 1.0

    for cx, cy, ang in zip(x, y, psi):
        c = np.cos(ang)
        s = np.sin(ang)
        rot = np.asarray([[c, -s], [s, c]], dtype=np.float64)
        poly = square_local @ rot.T
        poly[:, 0] += cx
        poly[:, 1] += cy

        minx = float(np.min(poly[:, 0]))
        maxx = float(np.max(poly[:, 0]))
        miny = float(np.min(poly[:, 1]))
        maxy = float(np.max(poly[:, 1]))

        ix0 = max(0, int(np.floor((minx - xmin) / res_x)))
        ix1 = min(nx - 1, int(np.ceil((maxx - xmin) / res_x)))
        iy0 = max(0, int(np.floor((miny - ymin) / res_y)))
        iy1 = min(ny - 1, int(np.ceil((maxy - ymin) / res_y)))
        if ix1 < ix0 or iy1 < iy0:
            continue

        xs = x_grid[ix0 : ix1 + 1]
        ys = y_grid[iy0 : iy1 + 1]
        xx, yy = np.meshgrid(xs, ys)
        pts = np.column_stack((xx.ravel(), yy.ravel()))
        inside = MplPath(poly).contains_points(pts).reshape(yy.shape)
        covered[iy0 : iy1 + 1, ix0 : ix1 + 1] |= inside

    return covered


def print_stats(label: str, cross: RelativeCrossings) -> None:
    if cross.x_error_m.size == 0:
        print(f"{label}: no crossovers found")
        return
    mean = float(np.mean(cross.x_error_m))
    std = float(np.std(cross.x_error_m, ddof=0))
    print(f"{label} crossovers: {cross.x_error_m.size}")
    print(f"{label} x-error mean [m]: {mean:.3f}")
    print(f"{label} x-error std  [m]: {std:.3f}")


def write_crossing_csv(path: Path, tgt: RelativeCrossings, uav: RelativeCrossings) -> None:
    import csv

    n = max(tgt.t_cross_ns.size, uav.t_cross_ns.size)
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "idx",
            "t_gv_target_cross_s",
            "x_err_gv_target_m",
            "t_gv_uav_cross_s",
            "x_err_gv_uav_m",
        ])
        for i in range(n):
            row = [i]
            if i < tgt.t_cross_ns.size:
                row += [tgt.t_cross_ns[i] * 1e-9, tgt.x_error_m[i]]
            else:
                row += ["", ""]
            if i < uav.t_cross_ns.size:
                row += [uav.t_cross_ns[i] * 1e-9, uav.x_error_m[i]]
            else:
                row += ["", ""]
            w.writerow(row)


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze turning-varying ROS2 bag with per-wavelength coverage bounds.")
    parser.add_argument("--bag", type=Path, default=Path("bags/turning_varying"))
    parser.add_argument("--outdir", type=Path, default=Path("processing/output/turning_varying"))
    parser.add_argument("--grid_res_m", type=float, default=2.0)
    args = parser.parse_args()
    args.outdir.mkdir(parents=True, exist_ok=True)

    tracks_geo = read_navsat_tracks(args.bag)
    lat0 = float(tracks_geo[TOPIC_GV].lat_deg[0])
    lon0 = float(tracks_geo[TOPIC_GV].lon_deg[0])
    h0 = float(tracks_geo[TOPIC_GV].alt_m[0])

    gv = geodetic_to_local_enu(tracks_geo[TOPIC_GV], lat0, lon0, h0)
    uav = geodetic_to_local_enu(tracks_geo[TOPIC_UAV], lat0, lon0, h0)
    target = geodetic_to_local_enu(tracks_geo[TOPIC_TARGET], lat0, lon0, h0)

    rel_target = compute_relative_in_gv_frame(target, gv)
    rel_uav = compute_relative_in_gv_frame(uav, gv)

    cross_target = find_crossings(rel_target)
    cross_uav = find_crossings(rel_uav)

    print_stats("GV-Target", cross_target)
    print_stats("GV-UAV", cross_uav)
    write_crossing_csv(args.outdir / "crossover_x_errors.csv", cross_target, cross_uav)

    n_cross = cross_target.t_cross_ns.size
    n_wavelengths = (n_cross - 1) // 2
    if n_wavelengths < 4:
        raise RuntimeError(f"Need at least 4 full wavelengths; found {n_wavelengths}")

    corridors: List[WavelengthCorridor] = []
    amplitudes: List[float] = []
    for w in range(n_wavelengths):
        t0 = float(cross_target.t_cross_ns[2 * w])
        t1 = float(cross_target.t_cross_ns[2 * w + 2])

        gv_seg = slice_with_interpolated_endpoints(gv, t0, t1)
        mask = (rel_target.t_ns.astype(np.float64) >= t0) & (rel_target.t_ns.astype(np.float64) <= t1)
        if np.count_nonzero(mask) < 2:
            continue

        y_rel = rel_target.y_rel_m[mask]
        y_min = float(np.min(y_rel))
        y_max = float(np.max(y_rel))
        amp = 0.5 * (y_max - y_min)

        lower_off = y_min - 90.0
        upper_off = y_max + 90.0
        lower, upper = build_offset_boundaries(gv_seg, lower_off, upper_off)
        poly = np.vstack([upper, lower[::-1]])

        corridors.append(WavelengthCorridor(t0_ns=t0, t1_ns=t1, lower=lower, upper=upper, polygon=poly, amplitude_m=amp))
        amplitudes.append(amp)

    if len(corridors) < 4:
        raise RuntimeError(f"Insufficient valid wavelength corridors: {len(corridors)}")

    def build_corridor_for_interval(t0_ns: float, t1_ns: float) -> Optional[WavelengthCorridor]:
        if t1_ns <= t0_ns:
            return None
        gv_seg = slice_with_interpolated_endpoints(gv, t0_ns, t1_ns)
        if gv_seg.t_ns.size < 2:
            return None
        mask = (rel_target.t_ns.astype(np.float64) >= t0_ns) & (rel_target.t_ns.astype(np.float64) <= t1_ns)
        if np.count_nonzero(mask) < 2:
            return None
        y_rel = rel_target.y_rel_m[mask]
        y_min = float(np.min(y_rel))
        y_max = float(np.max(y_rel))
        amp = 0.5 * (y_max - y_min)
        lower, upper = build_offset_boundaries(gv_seg, y_min - 90.0, y_max + 90.0)
        poly = np.vstack([upper, lower[::-1]])
        return WavelengthCorridor(t0_ns=t0_ns, t1_ns=t1_ns, lower=lower, upper=upper, polygon=poly, amplitude_m=amp)

    # Bounds drawing includes partial start/end intervals too.
    bounds_corridors: List[WavelengthCorridor] = []
    t_bounds_start = max(float(gv.t_ns[0]), float(target.t_ns[0]))
    t_bounds_end = min(float(gv.t_ns[-1]), float(target.t_ns[-1]))
    first_full_start = float(corridors[0].t0_ns)
    last_full_end = float(corridors[-1].t1_ns)
    first_lower_off, first_upper_off = infer_offsets_from_corridor(corridors[0], gv)
    prefix = None
    if first_full_start > t_bounds_start:
        gv_prefix = slice_with_interpolated_endpoints(gv, t_bounds_start, first_full_start)
        if gv_prefix.t_ns.size >= 2:
            lower_p, upper_p = build_offset_boundaries(gv_prefix, first_lower_off, first_upper_off)
            poly_p = np.vstack([upper_p, lower_p[::-1]])
            prefix = WavelengthCorridor(
                t0_ns=t_bounds_start,
                t1_ns=first_full_start,
                lower=lower_p,
                upper=upper_p,
                polygon=poly_p,
                amplitude_m=float(corridors[0].amplitude_m),
            )
    if prefix is not None:
        bounds_corridors.append(prefix)
    bounds_corridors.extend(corridors)
    last_lower_off, last_upper_off = infer_offsets_from_corridor(corridors[-1], gv)
    suffix = None
    if t_bounds_end > last_full_end:
        gv_suffix = slice_with_interpolated_endpoints(gv, last_full_end, t_bounds_end)
        if gv_suffix.t_ns.size >= 2:
            lower_s, upper_s = build_offset_boundaries(gv_suffix, last_lower_off, last_upper_off)
            poly_s = np.vstack([upper_s, lower_s[::-1]])
            suffix = WavelengthCorridor(
                t0_ns=last_full_end,
                t1_ns=t_bounds_end,
                lower=lower_s,
                upper=upper_s,
                polygon=poly_s,
                amplitude_m=float(corridors[-1].amplitude_m),
            )
    if suffix is not None:
        bounds_corridors.append(suffix)

    # Coverage calculation uses inner wavelengths only (exclude edge wavelengths),
    # while drawing still shows all wavelength bounds.
    calc_corridors = corridors[1:-1] if len(corridors) > 2 else corridors
    t_cov0 = float(calc_corridors[0].t0_ns)
    t_cov1 = float(calc_corridors[-1].t1_ns)

    half_footprint = 90.0

    xmin = min(float(np.min(c.polygon[:, 0])) for c in calc_corridors)
    xmax = max(float(np.max(c.polygon[:, 0])) for c in calc_corridors)
    ymin = min(float(np.min(c.polygon[:, 1])) for c in calc_corridors)
    ymax = max(float(np.max(c.polygon[:, 1])) for c in calc_corridors)
    # Ensure raster grid spans the full UAV path so shading appears end-to-end.
    xmin = min(xmin, float(np.min(uav.x_m) - half_footprint))
    xmax = max(xmax, float(np.max(uav.x_m) + half_footprint))
    ymin = min(ymin, float(np.min(uav.y_m) - half_footprint))
    ymax = max(ymax, float(np.max(uav.y_m) + half_footprint))

    res = float(args.grid_res_m)
    x_grid = np.arange(xmin, xmax + 0.5 * res, res, dtype=np.float64)
    y_grid = np.arange(ymin, ymax + 0.5 * res, res, dtype=np.float64)

    calc_polygons: List[np.ndarray] = [c.polygon for c in calc_corridors]
    # Bridge adjacent wavelength bounds so changing bounds form one connected area.
    for i in range(len(calc_corridors) - 1):
        c0 = calc_corridors[i]
        c1 = calc_corridors[i + 1]
        bridge = np.asarray([c0.upper[-1], c1.upper[0], c1.lower[0], c0.lower[-1]], dtype=np.float64)
        calc_polygons.append(bridge)
    corridor_mask = rasterize_polygon_union(calc_polygons, x_grid, y_grid)
    covered_mask_calc = rasterize_uav_footprints(
        uav=uav,
        t0_ns=t_cov0,
        t1_ns=t_cov1,
        x_grid=x_grid,
        y_grid=y_grid,
        footprint_w_m=180.0,
        footprint_h_m=180.0,
        grid_res_m=res,
    )
    covered_mask_plot = rasterize_uav_footprints(
        uav=uav,
        t0_ns=float(uav.t_ns[0]),
        t1_ns=float(uav.t_ns[-1]),
        x_grid=x_grid,
        y_grid=y_grid,
        footprint_w_m=180.0,
        footprint_h_m=180.0,
        grid_res_m=res,
    )

    covered_in = covered_mask_calc & corridor_mask
    corridor_cells = int(np.count_nonzero(corridor_mask))
    covered_cells = int(np.count_nonzero(covered_in))
    coverage_pct = 100.0 * covered_cells / corridor_cells if corridor_cells > 0 else 0.0

    cov = CoverageResult(
        coverage_percent=coverage_pct,
        covered_cells=covered_cells,
        corridor_cells=corridor_cells,
        x_grid=x_grid,
        y_grid=y_grid,
        covered_mask=covered_mask_plot,
        corridor_mask=corridor_mask,
    )

    # Pick a 4-wavelength window with strongest amplitude variation.
    amps = np.asarray([c.amplitude_m for c in corridors], dtype=np.float64)
    ranges = np.asarray([np.max(amps[i : i + 4]) - np.min(amps[i : i + 4]) for i in range(len(corridors) - 3)])
    w0 = int(np.argmax(ranges))
    w1 = w0 + 3

    t_plot0 = float(corridors[w0].t0_ns)
    t_plot1 = float(corridors[w1].t1_ns)

    gv_plot = slice_with_interpolated_endpoints(gv, t_plot0, t_plot1)
    target_plot = slice_with_interpolated_endpoints(target, t_plot0, t_plot1)

    uav_cross_in = cross_uav.t_cross_ns[
        (cross_uav.t_cross_ns.astype(np.float64) >= t_plot0)
        & (cross_uav.t_cross_ns.astype(np.float64) <= t_plot1)
    ]
    if uav_cross_in.size >= 2:
        uav_plot = slice_with_interpolated_endpoints(uav, float(uav_cross_in[0]), float(uav_cross_in[-1]))
    else:
        uav_plot = slice_with_interpolated_endpoints(uav, t_plot0, t_plot1)

    # Plot
    fig, ax = plt.subplots(figsize=(11, 6.5))

    rgba = np.zeros((cov.y_grid.size, cov.x_grid.size, 4), dtype=np.float32)
    rgba[..., 0] = 0.30
    rgba[..., 1] = 0.75
    rgba[..., 2] = 0.30
    rgba[..., 3] = np.where(cov.covered_mask, 0.22, 0.0)
    ax.imshow(
        rgba,
        origin="lower",
        extent=(float(cov.x_grid[0]), float(cov.x_grid[-1]), float(cov.y_grid[0]), float(cov.y_grid[-1])),
        interpolation="nearest",
        zorder=0,
    )

    # Draw full bounds including partial start/end intervals.
    first_bounds = True
    for c in bounds_corridors:
        lbl = "Coverage Bounds" if first_bounds else None
        first_bounds = False
        ax.plot(c.upper[:, 0], c.upper[:, 1], color="black", linestyle="--", linewidth=1.6, alpha=0.9, zorder=4, label=lbl)
        ax.plot(c.lower[:, 0], c.lower[:, 1], color="black", linestyle="--", linewidth=1.6, alpha=0.9, zorder=4)
    for i in range(len(bounds_corridors) - 1):
        c0 = bounds_corridors[i]
        c1 = bounds_corridors[i + 1]
        ax.plot(
            [c0.upper[-1, 0], c1.upper[0, 0]],
            [c0.upper[-1, 1], c1.upper[0, 1]],
            color="black",
            linestyle="--",
            linewidth=1.6,
            alpha=0.9,
            zorder=4,
        )
        ax.plot(
            [c0.lower[-1, 0], c1.lower[0, 0]],
            [c0.lower[-1, 1], c1.lower[0, 1]],
            color="black",
            linestyle="--",
            linewidth=1.6,
            alpha=0.9,
            zorder=4,
        )

    # Draw full trajectories, then crop.
    ax.plot(target.x_m, target.y_m, color="tab:green", linestyle=":", linewidth=2.5, label="Target", zorder=1)
    ax.plot(gv.x_m, gv.y_m, color="tab:blue", linewidth=3, label="GV", zorder=2)
    ax.plot(uav.x_m, uav.y_m, color="tab:orange", linewidth=2.5, label="UAV", zorder=3)

    # Full-frame visualization bounds: include full trajectories and shading extents.
    bounds_x = np.concatenate([c.upper[:, 0] for c in bounds_corridors] + [c.lower[:, 0] for c in bounds_corridors])
    bounds_y = np.concatenate([c.upper[:, 1] for c in bounds_corridors] + [c.lower[:, 1] for c in bounds_corridors])
    x_min_plot = min(float(np.min(gv.x_m)), float(np.min(target.x_m)), float(np.min(uav.x_m)), float(cov.x_grid[0]), float(np.min(bounds_x)))
    x_max_plot = max(float(np.max(gv.x_m)), float(np.max(target.x_m)), float(np.max(uav.x_m)), float(cov.x_grid[-1]), float(np.max(bounds_x)))
    y_min_plot = min(float(np.min(gv.y_m)), float(np.min(target.y_m)), float(np.min(uav.y_m)), float(cov.y_grid[0]), float(np.min(bounds_y)))
    y_max_plot = max(float(np.max(gv.y_m)), float(np.max(target.y_m)), float(np.max(uav.y_m)), float(cov.y_grid[-1]), float(np.max(bounds_y)))
    ax.set_xlim(0.0, x_max_plot + 25.0)
    ax.set_ylim(-230.0, 500.0)

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("")
    ax.grid(True, alpha=0.25)
    ax.set_aspect("equal", adjustable="box")
    fig.tight_layout()
    fig.savefig(args.outdir / "turning_varying_coverage.png", dpi=180, bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)

    print(f"Selected plot window wavelengths: {w0 + 1}..{w1 + 1} (4 wavelengths)")
    print(f"Amplitude range in plot window [m]: {float(np.max(amps[w0:w1+1]) - np.min(amps[w0:w1+1])):.2f}")
    print(f"Coverage in combined per-wavelength bounds [%]: {cov.coverage_percent:.2f}")
    print(f"Coverage cells: {cov.covered_cells}/{cov.corridor_cells}")
    print(f"Saved: {args.outdir / 'crossover_x_errors.csv'}")
    print(f"Saved: {args.outdir / 'turning_varying_coverage.png'}")


if __name__ == "__main__":
    main()
