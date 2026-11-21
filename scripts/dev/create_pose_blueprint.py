#!/usr/bin/env python3
"""Regenerate the pose/image/lidar layouts with rerun-sdk==0.43.2 (development only)."""
from pathlib import Path

import rerun as rr
import rerun.blueprint as rrb


def main():
    if rr.__version__ != "0.43.2":
        raise RuntimeError("Install rerun-sdk==0.43.2 to match the C++ SDK and Viewer")
    plots = []
    for axis, angle in zip("xyz", ("roll", "pitch", "yaw")):
        for group, component, title in (
            ("position", axis, f"{axis.upper()} (m)"),
            ("attitude_deg", angle, f"{angle.capitalize()} (deg)"),
        ):
            plots.append(rrb.TimeSeriesView(
                name=title,
                contents=[f"filter/state/{group}/{component}",
                          f"reference/aligned/{group}/{component}"],
            ))
    blueprint = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial3DView(name="Estimate / INS", origin="world", contents="world/**"),
                rrb.Horizontal(
                    rrb.Spatial2DView(name="Camera", origin="camera", contents="camera/**"),
                    rrb.Spatial3DView(name="LiDAR (IMU frame)", origin="sensors", contents="sensors/**"),
                ),
                row_shares=[2, 1],
            ),
            rrb.Grid(*plots, grid_columns=2),
            column_shares=[3, 2],
        ),
        rrb.TimePanel(timeline="sensor_time", play_state="Following", expanded=False),
        auto_layout=False,
        auto_views=False,
    )
    config_dir = Path(__file__).resolve().parents[2] / "config"
    for name in ("navinst.rbl", "msfslam.rbl"):
        blueprint.save("msfslam", config_dir / name)


if __name__ == "__main__":
    main()
