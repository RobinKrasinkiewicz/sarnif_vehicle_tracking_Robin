#!/usr/bin/env python3
"""Analyze straight-constant-speed bag for crossover x-errors.

For both GV-target and GV-UAV in local frame:
- find all y=0 crossover events (relative to GV path)
- record x error at each crossover
- print mean/std of crossover x error

Also selects a two-wavelength window (based on target crossovers) and plots:
- GV path
- UAV path
- target path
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
from matplotlib.patches import Rectangle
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
class RelativeCrossings:
    name: str
    t_cross_ns: np.ndarray
    x_error_m: np.ndarray


@dataclass
class CoverageOverlay:
    rgba: np.ndarray
    extent: Tuple[float, float, float, float]
    covered_cells: int
    total_cells: int

    @property
    def coverage_percent(self) -> float:
        if self.total_cells <= 0:
            return 0.0
        return 100.0 * float(self.covered_cells) / float(self.total_cells)


def read_navsat_tracks(bag_dir: Path) -> Dict[str, TopicTrack]:
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {meta.name: meta.type for meta in reader.get_all_topics_and_types()}

    tracks_raw: Dict[str, List[Tuple[int, float, float, float]]] = {topic: [] for topic in TOPICS}

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in tracks_raw:
            continue

        msg_type = get_message(topic_types[topic])
        msg = deserialize_message(data, msg_type)
        alt_m = float(msg.altitude)
        if not np.isfinite(alt_m):
            alt_m = 0.0
        tracks_raw[topic].append((int(t_ns), float(msg.latitude), float(msg.longitude), alt_m))

    tracks: Dict[str, TopicTrack] = {}
    for topic, rows in tracks_raw.items():
        if not rows:
            raise RuntimeError(f"No messages found on topic {topic}")

        arr = np.asarray(rows, dtype=np.float64)
        # sort by time just in case
        order = np.argsort(arr[:, 0])
        arr = arr[order]
        tracks[topic] = TopicTrack(
            t_ns=arr[:, 0].astype(np.int64),
            lat_deg=arr[:, 1],
            lon_deg=arr[:, 2],
            alt_m=arr[:, 3],
        )

    return tracks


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
    lat_rad = np.deg2rad(track.lat_deg)
    lon_rad = np.deg2rad(track.lon_deg)
    h_m = track.alt_m

    lat0_rad = np.deg2rad(lat0_deg)
    lon0_rad = np.deg2rad(lon0_deg)

    x, y, z = geodetic_to_ecef(lat_rad, lon_rad, h_m)
    x0, y0, z0 = geodetic_to_ecef(
        np.asarray([lat0_rad]),
        np.asarray([lon0_rad]),
        np.asarray([h0_m]),
    )

    dx = x - x0[0]
    dy = y - y0[0]
    dz = z - z0[0]

    sin_lat0 = np.sin(lat0_rad)
    cos_lat0 = np.cos(lat0_rad)
    sin_lon0 = np.sin(lon0_rad)
    cos_lon0 = np.cos(lon0_rad)

    # Standard ECEF -> ENU rotation at the reference point.
    east_m = -sin_lon0 * dx + cos_lon0 * dy
    north_m = -sin_lat0 * cos_lon0 * dx - sin_lat0 * sin_lon0 * dy + cos_lat0 * dz

    return LocalTrack(t_ns=track.t_ns, x_m=east_m, y_m=north_m)


def interpolate_to_times(src_t_ns: np.ndarray, src_vals: np.ndarray, dst_t_ns: np.ndarray) -> np.ndarray:
    src_t_s = src_t_ns.astype(np.float64) * 1e-9
    dst_t_s = dst_t_ns.astype(np.float64) * 1e-9
    return np.interp(dst_t_s, src_t_s, src_vals)


def compute_relative_xy(obj: LocalTrack, gv: LocalTrack) -> Tuple[np.ndarray, np.ndarray]:
    gv_x_at_obj = interpolate_to_times(gv.t_ns, gv.x_m, obj.t_ns)
    gv_y_at_obj = interpolate_to_times(gv.t_ns, gv.y_m, obj.t_ns)
    return obj.x_m - gv_x_at_obj, obj.y_m - gv_y_at_obj


def find_crossings(t_ns: np.ndarray, x_rel: np.ndarray, y_rel: np.ndarray) -> RelativeCrossings:
    t_cross: List[float] = []
    x_cross: List[float] = []

    eps = 1e-9
    for i in range(len(y_rel) - 1):
        y0 = y_rel[i]
        y1 = y_rel[i + 1]

        crosses = (y0 == 0.0) or (y1 == 0.0) or (y0 * y1 < 0.0)
        if not crosses:
            continue

        dy = y1 - y0
        if abs(dy) < eps:
            continue

        alpha = -y0 / dy
        if alpha < 0.0 or alpha > 1.0:
            continue

        ti = float(t_ns[i])
        tj = float(t_ns[i + 1])
        xi = x_rel[i]
        xj = x_rel[i + 1]

        tc = ti + alpha * (tj - ti)
        xc = xi + alpha * (xj - xi)

        # Deduplicate nearly-identical crossings
        if t_cross and abs(tc - t_cross[-1]) < 1e6:  # 1 ms
            continue

        t_cross.append(tc)
        x_cross.append(float(xc))

    return RelativeCrossings(
        name="",
        t_cross_ns=np.asarray(t_cross, dtype=np.float64),
        x_error_m=np.asarray(x_cross, dtype=np.float64),
    )


def select_center_segment_window(
    cross_t_ns: np.ndarray, fallback_t_ns: np.ndarray, segment_count: int = 4
) -> Tuple[float, float]:
    """Select a centered window spanning `segment_count` crossing-to-crossing segments."""
    if cross_t_ns.size >= segment_count + 1:
        n = cross_t_ns.size
        start_idx = max(0, n // 2 - segment_count // 2)
        if start_idx + segment_count >= n:
            start_idx = n - (segment_count + 1)
        end_idx = start_idx + segment_count
        return float(cross_t_ns[start_idx]), float(cross_t_ns[end_idx])

    # Fallback: use middle 30% of the run
    t0 = float(fallback_t_ns[0])
    t1 = float(fallback_t_ns[-1])
    span = t1 - t0
    return t0 + 0.35 * span, t0 + 0.65 * span


def nearest_crossing_index(cross_t_ns: np.ndarray, t_ns: float) -> int:
    if cross_t_ns.size == 0:
        return 0
    return int(np.argmin(np.abs(cross_t_ns.astype(np.float64) - float(t_ns))))


def expand_window_by_segments(
    cross_t_ns: np.ndarray,
    center_t0_ns: float,
    center_t1_ns: float,
    segments_each_side: int = 1,
) -> Tuple[float, float]:
    crossing_pad = max(0, int(segments_each_side))
    if cross_t_ns.size >= 2:
        i0 = nearest_crossing_index(cross_t_ns, center_t0_ns)
        i1 = nearest_crossing_index(cross_t_ns, center_t1_ns)
        if i1 < i0:
            i0, i1 = i1, i0
        s = max(0, i0 - crossing_pad)
        e = min(cross_t_ns.size - 1, i1 + crossing_pad)
        return float(cross_t_ns[s]), float(cross_t_ns[e])

    span = float(center_t1_ns - center_t0_ns)
    return float(center_t0_ns - 0.5 * span), float(center_t1_ns + 0.5 * span)


def select_crossing_span(cross_t_ns: np.ndarray, anchor_t_ns: float, crossings_apart: int = 4) -> Tuple[float, float]:
    """Return a span bounded by crossings_apart zero-crossings (two wavelengths when 4)."""
    if cross_t_ns.size >= crossings_apart + 1:
        start_idx = int(np.searchsorted(cross_t_ns, anchor_t_ns, side="left"))
        max_start = cross_t_ns.size - (crossings_apart + 1)
        start_idx = max(0, min(start_idx, max_start))
        end_idx = start_idx + crossings_apart
        return float(cross_t_ns[start_idx]), float(cross_t_ns[end_idx])

    if cross_t_ns.size >= 2:
        return float(cross_t_ns[0]), float(cross_t_ns[-1])

    # Degenerate fallback for too-few crossings.
    return float(anchor_t_ns), float(anchor_t_ns)


def select_inner_wavelength_bounds(target_cross_t_ns: np.ndarray, fallback_t_ns: np.ndarray) -> Tuple[float, float]:
    """Bounds from start of 2nd wavelength to end of 2nd-last wavelength."""
    m = target_cross_t_ns.size
    full_wavelengths = (m - 1) // 2
    if full_wavelengths >= 3:
        start_idx = 2  # start of wavelength 2
        end_idx = 2 * (full_wavelengths - 1)  # end of wavelength (N-1), i.e. second-last
        if end_idx > start_idx:
            return float(target_cross_t_ns[start_idx]), float(target_cross_t_ns[end_idx])

    # Fallback: use most of the run if not enough full wavelengths.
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
    """Select a centered N-wavelength window inside [outer_t0_ns, outer_t1_ns]."""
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

    # Remove duplicate timestamps from exact overlap at boundaries.
    keep = np.ones(arr_t.size, dtype=bool)
    keep[1:] = np.diff(arr_t) > 1e-6
    return LocalTrack(t_ns=arr_t[keep].astype(np.int64), x_m=arr_x[keep], y_m=arr_y[keep])


def compute_coverage_overlay(
    uav: LocalTrack,
    t_proc0_ns: float,
    t_proc1_ns: float,
    xlim: Tuple[float, float],
    ylim: Tuple[float, float],
    footprint_w_m: float = 180.0,
    footprint_h_m: float = 180.0,
    grid_res_m: float = 2.0,
) -> CoverageOverlay:
    xmin, xmax = xlim
    ymin, ymax = ylim
    if xmax <= xmin or ymax <= ymin:
        empty = np.zeros((1, 1, 4), dtype=np.float32)
        return CoverageOverlay(rgba=empty, extent=(xmin, xmax, ymin, ymax), covered_cells=0, total_cells=0)

    x_grid = np.arange(xmin, xmax + 0.5 * grid_res_m, grid_res_m, dtype=np.float64)
    y_grid = np.arange(ymin, ymax + 0.5 * grid_res_m, grid_res_m, dtype=np.float64)
    nx = x_grid.size
    ny = y_grid.size
    covered = np.zeros((ny, nx), dtype=bool)

    mask = (uav.t_ns.astype(np.float64) >= t_proc0_ns) & (uav.t_ns.astype(np.float64) <= t_proc1_ns)
    if np.count_nonzero(mask) < 2:
        rgba = np.zeros((ny, nx, 4), dtype=np.float32)
        return CoverageOverlay(rgba=rgba, extent=(xmin, xmax, ymin, ymax), covered_cells=0, total_cells=int(nx * ny))

    t = uav.t_ns[mask].astype(np.float64) * 1e-9
    x = uav.x_m[mask]
    y = uav.y_m[mask]

    vx = np.gradient(x, t, edge_order=1)
    vy = np.gradient(y, t, edge_order=1)
    speed = np.hypot(vx, vy)
    heading = np.arctan2(vy, vx)
    for i in range(1, heading.size):
        if speed[i] < 1e-3:
            heading[i] = heading[i - 1]

    # Distance-based decimation to keep runtime sane while preserving coverage fidelity.
    keep_idx = [0]
    last = 0
    min_step = max(0.5, 0.5 * grid_res_m)
    for i in range(1, x.size):
        if np.hypot(x[i] - x[last], y[i] - y[last]) >= min_step or i == x.size - 1:
            keep_idx.append(i)
            last = i
    keep_idx = np.asarray(keep_idx, dtype=np.int64)
    x = x[keep_idx]
    y = y[keep_idx]
    heading = heading[keep_idx]

    hw = 0.5 * footprint_w_m
    hh = 0.5 * footprint_h_m
    square_local = np.asarray([[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]], dtype=np.float64)

    for cx, cy, psi in zip(x, y, heading):
        c = np.cos(psi)
        s = np.sin(psi)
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
        xx, yy = np.meshgrid(xs, ys)
        pts = np.column_stack((xx.ravel(), yy.ravel()))
        inside = MplPath(poly).contains_points(pts).reshape(yy.shape)
        covered[iy0 : iy1 + 1, ix0 : ix1 + 1] |= inside

    rgba = np.zeros((ny, nx, 4), dtype=np.float32)
    rgba[..., 0] = 0.30  # light green
    rgba[..., 1] = 0.75
    rgba[..., 2] = 0.30
    rgba[..., 3] = np.where(covered, 0.22, 0.0)
    return CoverageOverlay(
        rgba=rgba,
        extent=(xmin, xmax, ymin, ymax),
        covered_cells=int(np.count_nonzero(covered)),
        total_cells=int(covered.size),
    )


def plot_two_wavelengths(
    out_path: Path,
    gv: LocalTrack,
    uav: LocalTrack,
    target: LocalTrack,
    t_analysis0_ns: float,
    t_analysis1_ns: float,
    t_plot0_ns: float,
    t_plot1_ns: float,
) -> CoverageOverlay:
    gv_analysis = slice_by_time(gv, t_analysis0_ns, t_analysis1_ns)
    target_analysis = slice_by_time(target, t_analysis0_ns, t_analysis1_ns)

    fig, ax = plt.subplots(figsize=(10, 6))

    # Analysis bounds: x from GV start/end, y from target min/max ± 90 m.
    if gv_analysis.x_m.size > 0:
        x_start = float(gv_analysis.x_m[0])
        x_end = float(gv_analysis.x_m[-1])
    else:
        x_start = float(np.min(target_analysis.x_m))
        x_end = float(np.max(target_analysis.x_m))
    xlim_analysis = (min(x_start, x_end), max(x_start, x_end))

    if target_analysis.y_m.size > 0:
        y_min_t = float(np.min(target_analysis.y_m))
        y_max_t = float(np.max(target_analysis.y_m))
    else:
        y_min_t = float(np.min(uav.y_m))
        y_max_t = float(np.max(uav.y_m))
    half_sweep_m = 90.0
    ylim_analysis = (y_min_t - half_sweep_m, y_max_t + half_sweep_m)

    # Coverage metric computed over analysis bounds.
    metric_overlay = compute_coverage_overlay(
        uav=uav,
        t_proc0_ns=float(uav.t_ns[0]),
        t_proc1_ns=float(uav.t_ns[-1]),
        xlim=xlim_analysis,
        ylim=ylim_analysis,
        footprint_w_m=180.0,
        footprint_h_m=180.0,
        grid_res_m=2.0,
    )

    # Visualization bounds rectangle spans the full run so start/end are shown.
    if gv.x_m.size > 0:
        bounds_x_start = float(gv.x_m[0])
        bounds_x_end = float(gv.x_m[-1])
    else:
        bounds_x_start = float(np.min(target.x_m))
        bounds_x_end = float(np.max(target.x_m))
    if target.y_m.size > 0:
        bounds_y_min = float(np.min(target.y_m))
        bounds_y_max = float(np.max(target.y_m))
    else:
        bounds_y_min = float(np.min(uav.y_m))
        bounds_y_max = float(np.max(uav.y_m))

    box_x0 = min(bounds_x_start, bounds_x_end)
    box_w = abs(bounds_x_end - bounds_x_start)
    box_y0 = bounds_y_min - half_sweep_m
    box_h = (bounds_y_max + half_sweep_m) - box_y0
    x_full = np.concatenate([gv.x_m, target.x_m, uav.x_m, np.asarray([box_x0, box_x0 + box_w])])
    y_full = np.concatenate([gv.y_m, target.y_m, uav.y_m, np.asarray([box_y0, box_y0 + box_h])])
    xlim_vis = (float(np.min(x_full)), float(np.max(x_full)))
    ylim_vis = (float(np.min(y_full) - 25.0), float(np.max(y_full) + 25.0))

    # Coverage visualization uses full UAV path over the visible crop,
    # including any coverage that falls outside the bounds rectangle.
    viz_overlay = compute_coverage_overlay(
        uav=uav,
        t_proc0_ns=float(uav.t_ns[0]),
        t_proc1_ns=float(uav.t_ns[-1]),
        xlim=xlim_vis,
        ylim=ylim_vis,
        footprint_w_m=180.0,
        footprint_h_m=180.0,
        grid_res_m=2.0,
    )
    ax.imshow(
        viz_overlay.rgba,
        origin="lower",
        extent=viz_overlay.extent,
        interpolation="nearest",
        zorder=0,
    )

    # Draw full trajectories, then crop with axis limits.
    ax.plot(
        target.x_m,
        target.y_m,
        color="tab:green",
        linestyle=":",
        linewidth=2.5,
        label="Target",
        zorder=1,
    )
    ax.plot(gv.x_m, gv.y_m, color="tab:blue", linewidth=3, label="GV", zorder=3)
    ax.plot(uav.x_m, uav.y_m, color="tab:orange", linewidth=2.5, label="UAV", zorder=4)

    # Coverage bounds rectangle.
    ax.add_patch(
        Rectangle(
            (box_x0, box_y0),
            box_w,
            box_h,
            fill=False,
            edgecolor="black",
            linewidth=1.8,
            linestyle="--",
            alpha=0.9,
            zorder=5,
            label="Coverage Bounds",
        )
    )

    ax.set_xlim(260.0, 800.0)
    ax.set_ylim(*ylim_vis)

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("")
    ax.grid(True, alpha=0.25)
    ax.set_aspect("equal", adjustable="box")
    fig.tight_layout()
    fig.savefig(out_path, dpi=180, bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)
    return metric_overlay


def print_stats(label: str, crossings: RelativeCrossings) -> None:
    if crossings.x_error_m.size == 0:
        print(f"{label}: no crossovers found")
        return

    mean = float(np.mean(crossings.x_error_m))
    std = float(np.std(crossings.x_error_m, ddof=0))
    print(f"{label} crossovers: {crossings.x_error_m.size}")
    print(f"{label} x-error mean [m]: {mean:.3f}")
    print(f"{label} x-error std  [m]: {std:.3f}")


def write_crossing_csv(path: Path, gv_target: RelativeCrossings, gv_uav: RelativeCrossings) -> None:
    import csv

    n = max(gv_target.t_cross_ns.size, gv_uav.t_cross_ns.size)
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "idx",
                "t_gv_target_cross_s",
                "x_err_gv_target_m",
                "t_gv_uav_cross_s",
                "x_err_gv_uav_m",
            ]
        )
        for i in range(n):
            row = [i]
            if i < gv_target.t_cross_ns.size:
                row += [gv_target.t_cross_ns[i] * 1e-9, gv_target.x_error_m[i]]
            else:
                row += ["", ""]

            if i < gv_uav.t_cross_ns.size:
                row += [gv_uav.t_cross_ns[i] * 1e-9, gv_uav.x_error_m[i]]
            else:
                row += ["", ""]
            writer.writerow(row)


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze straight constant-speed ROS2 bag crossovers.")
    parser.add_argument(
        "--bag",
        type=Path,
        default=Path("bags/straight_constant"),
        help="Path to rosbag directory",
    )
    parser.add_argument(
        "--outdir",
        type=Path,
        default=Path("processing/output/straight_constant"),
        help="Output directory for plot and CSV",
    )
    args = parser.parse_args()

    args.outdir.mkdir(parents=True, exist_ok=True)

    tracks_geo = read_navsat_tracks(args.bag)

    lat0 = float(tracks_geo[TOPIC_GV].lat_deg[0])
    lon0 = float(tracks_geo[TOPIC_GV].lon_deg[0])
    h0 = float(tracks_geo[TOPIC_GV].alt_m[0])

    gv = geodetic_to_local_enu(tracks_geo[TOPIC_GV], lat0, lon0, h0)
    uav = geodetic_to_local_enu(tracks_geo[TOPIC_UAV], lat0, lon0, h0)
    target = geodetic_to_local_enu(tracks_geo[TOPIC_TARGET], lat0, lon0, h0)

    x_rel_target, y_rel_target = compute_relative_xy(target, gv)
    x_rel_uav, y_rel_uav = compute_relative_xy(uav, gv)

    gv_target_cross = find_crossings(target.t_ns, x_rel_target, y_rel_target)
    gv_target_cross.name = "GV-Target"

    gv_uav_cross = find_crossings(uav.t_ns, x_rel_uav, y_rel_uav)
    gv_uav_cross.name = "GV-UAV"

    print_stats("GV-Target", gv_target_cross)
    print_stats("GV-UAV", gv_uav_cross)

    write_crossing_csv(args.outdir / "crossover_x_errors.csv", gv_target_cross, gv_uav_cross)

    t_analysis0_ns, t_analysis1_ns = select_inner_wavelength_bounds(
        gv_target_cross.t_cross_ns, target.t_ns
    )
    t_plot0_ns, t_plot1_ns = select_middle_wavelength_bounds(
        gv_target_cross.t_cross_ns, t_analysis0_ns, t_analysis1_ns, wavelengths=3
    )
    overlay = plot_two_wavelengths(
        out_path=args.outdir / "two_wavelength_paths.png",
        gv=gv,
        uav=uav,
        target=target,
        t_analysis0_ns=t_analysis0_ns,
        t_analysis1_ns=t_analysis1_ns,
        t_plot0_ns=t_plot0_ns,
        t_plot1_ns=t_plot1_ns,
    )
    print(f"Coverage in bounds [%]: {overlay.coverage_percent:.2f}")
    if overlay.total_cells > 0:
        print(f"Coverage cells: {overlay.covered_cells}/{overlay.total_cells}")

    print(f"Saved: {args.outdir / 'crossover_x_errors.csv'}")
    print(f"Saved: {args.outdir / 'two_wavelength_paths.png'}")


if __name__ == "__main__":
    main()
