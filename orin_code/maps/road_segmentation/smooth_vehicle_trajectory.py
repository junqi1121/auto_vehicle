#!/usr/bin/env python3
"""Smooth front_link geometry and export comparable route/motion figures.

The input is t x y z qx qy qz qw in map coordinates. Original timestamps and
pose correspondence are retained: this smooths geometry, not vehicle speed.
No launch files or controller parameters are changed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from workspace_runtime import activate

ROOT = activate()

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

from convert_trajectory_to_front_link import _validate_rows, _write_text
from trajectory_smoothing import smooth_trajectory


BEFORE = "#D56A48"
AFTER = "#126E94"


def geometry_metrics(rear, stations, yaw, wheelbase):
    xy = rear[:, :2]
    derivative = np.gradient(xy, stations, axis=0, edge_order=2)
    second = np.gradient(derivative, stations, axis=0, edge_order=2)
    speed = np.linalg.norm(derivative, axis=1)
    curvature = (derivative[:, 0] * second[:, 1] - derivative[:, 1] * second[:, 0]) / speed**3
    rate = np.gradient(curvature, stations, edge_order=2)
    tangent = np.arctan2(derivative[:, 1], derivative[:, 0])
    heading_error = np.arctan2(np.sin(tangent - yaw), np.cos(tangent - yaw))
    # Identical support and estimator for both paths. Avoid boundary/stop bias
    # in the headline roughness statistic; full profiles remain in the plots.
    margin = min(10., stations[-1] / 10.)
    interior = (stations >= margin) & (stations <= stations[-1] - margin)
    metrics = {
        "curvature_rate_rms_interior_per_m2": float(np.sqrt(np.mean(rate[interior]**2))),
        "curvature_abs_p95_interior_per_m": float(np.quantile(abs(curvature[interior]), .95)),
        "curvature_abs_max_interior_per_m": float(abs(curvature[interior]).max()),
        "rear_tangent_heading_error_p95_interior_deg": float(
            np.rad2deg(np.quantile(abs(heading_error[interior]), .95))),
        "steering_proxy_abs_max_interior_deg": float(
            np.rad2deg(np.arctan(wheelbase * abs(curvature[interior]).max()))),
        "excluded_endpoint_distance_m": margin,
    }
    return metrics, {"curvature": curvature, "curvature_rate": rate,
                     "heading_error_deg": np.rad2deg(heading_error),
                     "steering_deg": np.rad2deg(np.arctan(wheelbase * curvature))}


def _style(ax, xlabel=None, ylabel=None):
    ax.grid(True, alpha=.18)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    if xlabel:
        ax.set_xlabel(xlabel)
    if ylabel:
        ax.set_ylabel(ylabel)


def make_plots(original, smoothed, diagnostics, report, directory):
    s = np.asarray(diagnostics["source_s"])
    rear_before = np.asarray(diagnostics["original_rear"])
    rear_after = np.asarray(diagnostics["smooth_rear"])
    rpy_before = np.asarray(diagnostics["original_rpy"])
    rpy_after = np.asarray(diagnostics["smooth_rpy"])
    before_metrics, before_profile = geometry_metrics(rear_before, s, rpy_before[:, 2], report["wheelbase_m"])
    after_metrics, after_profile = geometry_metrics(rear_after, s, rpy_after[:, 2], report["wheelbase_m"])
    xy_before, xy_after = original[:, 1:3], smoothed[:, 1:3]
    displacement = np.linalg.norm(xy_after - xy_before, axis=1)
    improvement = 100 * (1 - after_metrics["curvature_rate_rms_interior_per_m2"]
                         / before_metrics["curvature_rate_rms_interior_per_m2"])
    report["before"] = before_metrics
    report["after"] = after_metrics
    report["curvature_rate_rms_reduction_percent"] = improvement
    report["xy_displacement_rms_m"] = float(np.sqrt(np.mean(displacement**2)))
    report["xy_displacement_p95_m"] = float(np.quantile(displacement, .95))
    report["xy_displacement_max_m"] = float(displacement.max())

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                         "axes.titlesize": 12, "figure.facecolor": "white",
                         "savefig.facecolor": "white"})
    fig = plt.figure(figsize=(15, 10))
    grid = fig.add_gridspec(2, 3, width_ratios=(1.0, 1.0, 1.35), hspace=.3, wspace=.29)
    ax_before = fig.add_subplot(grid[:, 0])
    ax_after = fig.add_subplot(grid[:, 1])
    combined = np.vstack((xy_before, xy_after))
    low, high = combined.min(axis=0) - 8., combined.max(axis=0) + 8.
    for ax, xy, color, title in ((ax_before, xy_before, BEFORE, "Before | recorded front_link"),
                                 (ax_after, xy_after, AFTER, "After | smoothed front_link")):
        ax.plot(xy[:, 0], xy[:, 1], color=color, lw=1.8)
        ax.scatter(xy[0, 0], xy[0, 1], marker="o", s=45, color="#21844A", zorder=5, label="Start")
        ax.scatter(xy[-1, 0], xy[-1, 1], marker="s", s=32, color="#403F44", zorder=5, label="End")
        ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), title=title)
        ax.set_aspect("equal", adjustable="box")
        _style(ax, "Map X [m]", "Map Y [m]")
    ax_after.legend(loc="lower right", fontsize=8, framealpha=.9)

    # Select the strongest interior turn and strongest near-straight correction.
    interior = (s > 15) & (s < s[-1] - 15)
    turn_candidates = np.flatnonzero(interior)
    turn = turn_candidates[np.argmax(abs(before_profile["curvature"][interior]))]
    straight_candidates = np.flatnonzero(interior & (abs(after_profile["curvature"]) < .01))
    straight = (straight_candidates[np.argmax(displacement[straight_candidates])]
                if len(straight_candidates) else turn_candidates[np.argmax(displacement[interior])])
    for index, center, title in ((0, turn, "Corner detail"), (1, straight, "Straight-section detail")):
        ax = fig.add_subplot(grid[index, 2])
        chosen = np.abs(s - s[center]) <= (11. if index == 0 else 7.)
        heading = rpy_after[center, 2]
        local_axes = np.array([[np.cos(heading), -np.sin(heading)],
                               [np.sin(heading), np.cos(heading)]])
        for xy, color, label in ((xy_before, BEFORE, "Before"), (xy_after, AFTER, "After")):
            displayed = xy[chosen] if index == 0 else (xy[chosen] - xy_after[center]).dot(local_axes)
            ax.plot(displayed[:, 0], displayed[:, 1], "o-", color=color, lw=1.5, ms=3, label=label)
        ax.set_title(f"{title} | station {s[center]:.0f} m")
        if index == 0:
            ax.set_aspect("equal", adjustable="datalim")
            _style(ax, "Map X [m]", "Map Y [m]")
        else:
            _style(ax, "Along-track [m]", "Cross-track [m]")
            ax.text(.02, .03, "Lateral scale expanded", transform=ax.transAxes, fontsize=8)
        ax.legend(fontsize=8)
    fig.suptitle("Vehicle trajectory smoothing — route comparison", fontsize=18, y=.98)
    fig.text(.5, .035,
             f"{len(original)} poses retained  |  Max XY change {displacement.max():.3f} m"
             f"  |  Endpoints preserved  |  Same map coordinates",
             ha="center", fontsize=11)
    fig.subplots_adjust(top=.91, bottom=.10)
    route_path = directory / "trajectory_before_after.png"
    fig.savefig(str(route_path), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(15, 11), sharex=True)
    labels = (("curvature", "Rear-path curvature", "Curvature [1/m]"),
              ("steering_deg", "Nominal bicycle-model steering", "Steering proxy [deg]"))
    for ax, (field, title, ylabel) in zip(axes[0], labels):
        ax.plot(s, before_profile[field], color=BEFORE, lw=1, alpha=.8, label="Before")
        ax.plot(s, after_profile[field], color=AFTER, lw=1.5, label="After")
        ax.set_title(title)
        _style(ax, ylabel=ylabel)
    for angle in (-30, 30):
        axes[0, 1].axhline(angle, color="#555555", ls="--", lw=.8)
    axes[0, 1].text(.02, .94, "Dashed: configured nominal ±30°", transform=axes[0, 1].transAxes,
                    va="top", fontsize=8)
    ax = axes[1, 0]
    for rpy, color, label in ((rpy_before, BEFORE, "Before"), (rpy_after, AFTER, "After")):
        ax.plot(s, np.rad2deg(np.unwrap(rpy[:, 2])), color=color, lw=1.2, label=label)
    ax.set_title("Vehicle heading (at base reference point)")
    _style(ax, ylabel="Unwrapped yaw [deg]")
    ax = axes[1, 1]
    ax.plot(s, before_profile["heading_error_deg"], color=BEFORE, lw=1, label="Before")
    ax.plot(s, after_profile["heading_error_deg"], color=AFTER, lw=1.5, label="After")
    ax.set_title("Rear-path tangent / body-heading consistency")
    _style(ax, ylabel="Heading difference [deg]")
    ax = axes[2, 0]
    ax.plot(s, displacement, color=AFTER, lw=1.4)
    ax.axhline(report["max_deviation_limit_m"], color="#555555", ls="--", lw=1)
    ax.set_title("Change from recorded front_link position")
    ax.set_ylim(0, max(report["max_deviation_limit_m"] * 1.12, displacement.max() * 1.1))
    _style(ax, "Original base-path distance [m]", "XY displacement [m]")
    ax = axes[2, 1]
    ax.plot(s, original[:, 3], color=BEFORE, lw=1, label="Before")
    ax.plot(s, smoothed[:, 3], color=AFTER, lw=1.5, label="After")
    ax.set_title("Front reference-point elevation")
    _style(ax, "Original base-path distance [m]", "Map Z [m]")
    axes[0, 0].legend(loc="upper right", fontsize=9)
    fig.suptitle("Vehicle trajectory smoothing — geometry and heading", fontsize=18, y=.99)
    fig.text(.5, .025,
             f"Interior curvature-rate RMS reduced by {improvement:.1f}% (same estimator; 10 m endpoint margins).\n"
             "Recorded timestamps retained; these are spatial diagnostics, not an acceleration or clearance validation.",
             ha="center", fontsize=10)
    fig.tight_layout(rect=(0, .065, 1, .96), h_pad=2.)
    motion_path = directory / "motion_before_after.png"
    fig.savefig(str(motion_path), dpi=180)
    plt.close(fig)
    report["figures"] = [str(route_path), str(motion_path)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "outputs_localization/new_trajectory_try.txt")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "outputs_localization/smoothing")
    parser.add_argument("--max-deviation", type=float, default=.5)
    parser.add_argument("--wheelbase", type=float, default=2.9)
    args = parser.parse_args(argv)
    source = args.input.resolve()
    source_bytes = source.read_bytes()
    original = np.loadtxt(source, ndmin=2)
    _validate_rows(original)
    rows, summary, diagnostics = smooth_trajectory(
        original, max_deviation=args.max_deviation, wheelbase=args.wheelbase)
    _validate_rows(rows)
    directory = args.output_dir.resolve()
    output = directory / (source.stem + "_smoothed.txt")
    if output == source or (output.exists() and output.samefile(source)):
        raise ValueError("smoothed output must differ from the input")
    directory.mkdir(parents=True, exist_ok=True)
    report = {"input": str(source), "input_sha256": hashlib.sha256(source_bytes).hexdigest(),
              "output": str(output), "pose_count": len(rows), "world_frame": "map",
              "pose_frame": "front_link", "wheelbase_m": args.wheelbase,
              "max_deviation_limit_m": args.max_deviation, "smoothing": summary,
              "timestamps_preserved": bool(np.array_equal(rows[:, 0], original[:, 0])),
              "endpoint_xyz_max_error_m": float(abs(rows[[0, -1], 1:4] - original[[0, -1], 1:4]).max()),
              "method_reference": "https://docs.scipy.org/doc/scipy-1.3.3/reference/generated/scipy.interpolate.UnivariateSpline.html",
              "scope": "Spatial smoothing; recorded timestamps retained; no speed/acceleration optimization or obstacle-clearance check."}
    make_plots(original, rows, diagnostics, report, directory)
    import io
    stream = io.StringIO()
    np.savetxt(stream, rows, fmt="%.9f", delimiter=" ")
    text = stream.getvalue()
    serialized = np.loadtxt(io.StringIO(text), ndmin=2)
    _validate_rows(serialized)
    if (not np.array_equal(serialized[:, 0], original[:, 0])
            or np.max(np.linalg.norm(serialized[:, 1:3] - original[:, 1:3], axis=1)) > args.max_deviation + 1e-8):
        raise ValueError("serialized trajectory violates timestamps or displacement bound")
    np.testing.assert_allclose(serialized[[0, -1], 1:4], original[[0, -1], 1:4], atol=5.1e-10, rtol=0)
    report["output_sha256"] = hashlib.sha256(text.encode("ascii")).hexdigest()
    if source.read_bytes() != source_bytes:
        raise ValueError("input changed during smoothing")
    _write_text(output, text)
    _write_text(directory / "smoothing_report.json", json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
