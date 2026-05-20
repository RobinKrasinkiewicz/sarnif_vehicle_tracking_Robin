#!/usr/bin/env python3
"""Turning-constant bag analysis with curved coverage bounds.

- Computes GV-Target and GV-UAV crossover x-error stats in GV local frame.
- Defines analysis span from 2nd wavelength start to 2nd-last wavelength end.
- Defines curved coverage bounds as a corridor around GV path:
    lateral in [min(target_lat_rel)-90, max(target_lat_rel)+90] (meters)
- Computes coverage % inside that curved corridor using full UAV path footprints
  (180m x 180m squares aligned with UAV heading).
- Plots middle 3 wavelengths (for visualization only), with curved bounds.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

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
    heading = np.unwrap(np.arctan2(vy, vx))
    return heading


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
    eps = 1e-9

    y = rel.y_rel_m
    x = rel.x_rel_m
    t = rel.t_ns.astype(np.float64)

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


def select_inner_wavelength_bounds(target_cross_t_ns: np.ndarray, fallback_t_ns: np.ndarray) -> Tuple[float, float]:
    m = target_cross_t_ns.size
    full_wavelengths = (m - 1) // 2
    if full_wavelengths >= 3:
        start_idx = 2
        end_idx = 2 * (full_wavelengths - 1)
        if end_idx > start_idx:
            return float(target_cross_t_ns[start_idx]), float(target_cross_t_ns[end_idx])

    t0 = float(fallback_t_ns[0])
    t1 = float(fallback_t_ns[-1])
    span = t1 - t0
    return t0 + 0.1 * span, t1 - 0.1 * span


def select_middle_wavelength_bounds(
    target_cross_t_ns: np.ndarray,
    outer_t0_ns: float,
    outer_t1_ns: float,
    wavelengths: int = 3,
) -> Tuple[float, float]:
    seg_count = 2 * max(1, int(wavelengths))
    idx = np.where(
        (target_cross_t_ns.astype(np.float64) >= outer_t0_ns)
        & (target_cross_t_ns.astype(np.float64) <= outer_t1_ns)
    )[0]
    if idx.size >= seg_count + 1:
        local_start = max(0, idx.size // 2 - seg_count // 2)
        if local_start + seg_count >= idx.size:
            local_start = idx.size - (seg_count + 1)
        s = int(idx[local_start])
        e = int(idx[local_start + seg_count])
        return float(target_cross_t_ns[s]), float(target_cross_t_ns[e])
    return float(outer_t0_ns), float(outer_t1_ns)


def slice_by_time(track: LocalTrack, t0_ns: float, t1_ns: float) -> LocalTrack:
    mask = (track.t_ns.astype(np.float64) >= t0_ns) & (track.t_ns.astype(np.float64) <= t1_ns)
    return LocalTrack(t_ns=track.t_ns[mask], x_m=track.x_m[mask], y_m=track.y_m[mask])


def interp_track_xy(track: LocalTrack, t_ns: float) -> Tuple[float, float]:
    t_s = track.t_ns.astype(np.float64) * 1e-9
    q_s = float(t_ns) * 1e-9
    x = float(np.interp(q_s, t_s, track.x_m))
    y = float(np.interp(q_s, t_s, track.y_m))
    return x, y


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


def decimate_by_distance(x: np.ndarray, y: np.ndarray, min_step_m: float) -> np.ndarray:
    keep = [0]
    last = 0
    for i in range(1, x.size):
        if np.hypot(x[i] - x[last], y[i] - y[last]) >= min_step_m or i == x.size - 1:
            keep.append(i)
            last = i
    return np.asarray(keep, dtype=np.int64)


def build_offset_boundaries(gv_seg: LocalTrack, lower_offset_m: float, upper_offset_m: float) -> Tuple[np.ndarray, np.ndarray]:
    t = gv_seg.t_ns.astype(np.float64) * 1e-9
    if t.size < 2:
        raise RuntimeError("Not enough GV samples to build boundaries")

    vx = np.gradient(gv_seg.x_m, t, edge_order=1)
    vy = np.gradient(gv_seg.y_m, t, edge_order=1)
    psi = np.arctan2(vy, vx)

    left_nx = -np.sin(psi)
    left_ny = np.cos(psi)

    upper = np.column_stack((gv_seg.x_m + left_nx * upper_offset_m, gv_seg.y_m + left_ny * upper_offset_m))
    lower = np.column_stack((gv_seg.x_m + left_nx * lower_offset_m, gv_seg.y_m + left_ny * lower_offset_m))
    return lower, upper


def compute_curved_coverage(
    uav: LocalTrack,
    corridor_polygon: np.ndarray,
    footprint_w_m: float = 180.0,
    footprint_h_m: float = 180.0,
    grid_res_m: float = 2.0,
) -> CoverageResult:
    # Grid should include both corridor extents and UAV footprint extents,
    # so visualization also shows coverage that goes outside bounds.
    half_w = 0.5 * footprint_w_m
    half_h = 0.5 * footprint_h_m
    xmin = min(float(np.min(corridor_polygon[:, 0])), float(np.min(uav.x_m) - half_w))
    xmax = max(float(np.max(corridor_polygon[:, 0])), float(np.max(uav.x_m) + half_w))
    ymin = min(float(np.min(corridor_polygon[:, 1])), float(np.min(uav.y_m) - half_h))
    ymax = max(float(np.max(corridor_polygon[:, 1])), float(np.max(uav.y_m) + half_h))

    x_grid = np.arange(xmin, xmax + 0.5 * grid_res_m, grid_res_m, dtype=np.float64)
    y_grid = np.arange(ymin, ymax + 0.5 * grid_res_m, grid_res_m, dtype=np.float64)
    nx = x_grid.size
    ny = y_grid.size

    xx, yy = np.meshgrid(x_grid, y_grid)
    pts = np.column_stack((xx.ravel(), yy.ravel()))
    corridor_mask = MplPath(corridor_polygon).contains_points(pts).reshape(ny, nx)
    covered_mask = np.zeros((ny, nx), dtype=bool)

    t = uav.t_ns.astype(np.float64) * 1e-9
    x = uav.x_m
    y = uav.y_m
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

    for cx, cy, ang in zip(x, y, psi):
        c = np.cos(ang)
        s = np.sin(ang)
        rot = np.asarray([[c, -s], [s, c]], dtype=np.float64)
        poly = square_local @ rot.T
        poly[:, 0] += cx
        poly[:, 1] += cy

        minx = np.min(poly[:, 0])
        maxx = np.max(poly[:, 0])
        miny = np.min(poly[:, 1])
        maxy = np.max(poly[:, 1])
        if maxx < xmin or minx > xmax or maxy < ymin or miny > ymax:
            continue

        ix0 = max(0, int(np.floor((minx - xmin) / grid_res_m)))
        ix1 = min(nx - 1, int(np.ceil((maxx - xmin) / grid_res_m)))
        iy0 = max(0, int(np.floor((miny - ymin) / grid_res_m)))
        iy1 = min(ny - 1, int(np.ceil((maxy - ymin) / grid_res_m)))
        if ix1 < ix0 or iy1 < iy0:
            continue

        xs = x_grid[ix0 : ix1 + 1]
        ys = y_grid[iy0 : iy1 + 1]
        xxb, yyb = np.meshgrid(xs, ys)
        ptsb = np.column_stack((xxb.ravel(), yyb.ravel()))
        inside = MplPath(poly).contains_points(ptsb).reshape(yyb.shape)
        covered_mask[iy0 : iy1 + 1, ix0 : ix1 + 1] |= inside

    in_corridor = corridor_mask
    covered_in_corridor = covered_mask & corridor_mask
    total = int(np.count_nonzero(in_corridor))
    covered = int(np.count_nonzero(covered_in_corridor))
    pct = 100.0 * covered / total if total > 0 else 0.0

    return CoverageResult(
        coverage_percent=pct,
        covered_cells=covered,
        corridor_cells=total,
        x_grid=x_grid,
        y_grid=y_grid,
        covered_mask=covered_mask,
        corridor_mask=corridor_mask,
    )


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
    parser = argparse.ArgumentParser(description="Analyze turning-constant ROS2 bag with curved coverage bounds.")
    parser.add_argument("--bag", type=Path, default=Path("bags/turning_constant"))
    parser.add_argument("--outdir", type=Path, default=Path("processing/output/turning_constant"))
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

    t_analysis0, t_analysis1 = select_inner_wavelength_bounds(cross_target.t_cross_ns, target.t_ns)
    t_plot0, t_plot1 = select_middle_wavelength_bounds(cross_target.t_cross_ns, t_analysis0, t_analysis1, wavelengths=3)

    gv_analysis = slice_with_interpolated_endpoints(gv, t_analysis0, t_analysis1)
    gv_plot = slice_with_interpolated_endpoints(gv, t_plot0, t_plot1)
    target_plot = slice_with_interpolated_endpoints(target, t_plot0, t_plot1)

    # Ensure UAV plotted path starts/ends at GV intersections within the plotted window.
    uav_cross_in = cross_uav.t_cross_ns[
        (cross_uav.t_cross_ns.astype(np.float64) >= t_plot0)
        & (cross_uav.t_cross_ns.astype(np.float64) <= t_plot1)
    ]
    if uav_cross_in.size >= 2:
        uav_t0 = float(uav_cross_in[0])
        uav_t1 = float(uav_cross_in[-1])
    else:
        uav_t0 = float(t_plot0)
        uav_t1 = float(t_plot1)
    uav_plot = slice_with_interpolated_endpoints(uav, uav_t0, uav_t1)

    mask_target_analysis = (rel_target.t_ns.astype(np.float64) >= t_analysis0) & (rel_target.t_ns.astype(np.float64) <= t_analysis1)
    if np.count_nonzero(mask_target_analysis) == 0:
        raise RuntimeError("No target samples in analysis interval")

    min_lat = float(np.min(rel_target.y_rel_m[mask_target_analysis]))
    max_lat = float(np.max(rel_target.y_rel_m[mask_target_analysis]))
    lower_offset = min_lat - 90.0
    upper_offset = max_lat + 90.0

    lower_analysis, upper_analysis = build_offset_boundaries(gv_analysis, lower_offset, upper_offset)
    corridor_poly = np.vstack([upper_analysis, lower_analysis[::-1]])

    # For visualization, draw curved bounds over the full overlapping GV/target run
    # so start/end are not missing.
    t_bounds0 = max(float(gv.t_ns[0]), float(target.t_ns[0]))
    t_bounds1 = min(float(gv.t_ns[-1]), float(target.t_ns[-1]))
    gv_bounds = slice_with_interpolated_endpoints(gv, t_bounds0, t_bounds1)
    mask_target_bounds = (rel_target.t_ns.astype(np.float64) >= t_bounds0) & (rel_target.t_ns.astype(np.float64) <= t_bounds1)
    if np.count_nonzero(mask_target_bounds) > 0:
        min_lat_bounds = float(np.min(rel_target.y_rel_m[mask_target_bounds]))
        max_lat_bounds = float(np.max(rel_target.y_rel_m[mask_target_bounds]))
    else:
        min_lat_bounds = min_lat
        max_lat_bounds = max_lat
    lower_bounds, upper_bounds = build_offset_boundaries(gv_bounds, min_lat_bounds - 90.0, max_lat_bounds + 90.0)

    cov = compute_curved_coverage(
        uav=uav,
        corridor_polygon=corridor_poly,
        footprint_w_m=180.0,
        footprint_h_m=180.0,
        grid_res_m=2.0,
    )

    # Plot
    fig, ax = plt.subplots(figsize=(10, 6))

    # Coverage shading inside curved corridor.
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

    # Draw full curved bounds and full trajectories.
    ax.plot(upper_bounds[:, 0], upper_bounds[:, 1], color="black", linestyle="--", linewidth=1.8, label="Coverage Bounds", zorder=4)
    ax.plot(lower_bounds[:, 0], lower_bounds[:, 1], color="black", linestyle="--", linewidth=1.8, zorder=4)

    ax.plot(target.x_m, target.y_m, color="tab:green", linestyle=":", linewidth=2.5, label="Target", zorder=1)
    ax.plot(gv.x_m, gv.y_m, color="tab:blue", linewidth=3, label="GV", zorder=2)
    ax.plot(uav.x_m, uav.y_m, color="tab:orange", linewidth=2.5, label="UAV", zorder=3)

    # Full-frame visualization bounds.
    x_min_plot = min(
        float(np.min(gv.x_m)),
        float(np.min(target.x_m)),
        float(np.min(uav.x_m)),
        float(np.min(upper_bounds[:, 0])),
        float(np.min(lower_bounds[:, 0])),
        float(cov.x_grid[0]),
    )
    x_max_plot = max(
        float(np.max(gv.x_m)),
        float(np.max(target.x_m)),
        float(np.max(uav.x_m)),
        float(np.max(upper_bounds[:, 0])),
        float(np.max(lower_bounds[:, 0])),
        float(cov.x_grid[-1]),
    )
    y_min_plot = min(
        float(np.min(gv.y_m)),
        float(np.min(target.y_m)),
        float(np.min(uav.y_m)),
        float(np.min(upper_bounds[:, 1])),
        float(np.min(lower_bounds[:, 1])),
        float(cov.y_grid[0]),
    )
    y_max_plot = max(
        float(np.max(gv.y_m)),
        float(np.max(target.y_m)),
        float(np.max(uav.y_m)),
        float(np.max(upper_bounds[:, 1])),
        float(np.max(lower_bounds[:, 1])),
        float(cov.y_grid[-1]),
    )
    ax.set_xlim(50.0, x_max_plot + 25.0)
    ax.set_ylim(275.0, 1000.0)

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("")
    ax.grid(True, alpha=0.25)
    ax.set_aspect("equal", adjustable="box")
    fig.tight_layout()
    fig.savefig(args.outdir / "turning_constant_coverage.png", dpi=180, bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)

    print(f"Coverage in curved bounds [%]: {cov.coverage_percent:.2f}")
    print(f"Coverage cells: {cov.covered_cells}/{cov.corridor_cells}")
    print(f"Saved: {args.outdir / 'crossover_x_errors.csv'}")
    print(f"Saved: {args.outdir / 'turning_constant_coverage.png'}")


if __name__ == "__main__":
    main()
