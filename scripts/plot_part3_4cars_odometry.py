#!/usr/bin/env python3
"""Plot all four vehicle odometry tracks, speeds, and heading from exported CSVs.

Generates PNG figures for the course report. ROS 2 is NOT needed for this step.
"""
from __future__ import annotations
import argparse
import csv
from pathlib import Path

VEHICLES = ("ego", "opp1", "opp2", "opp3")


def main():
    parser = argparse.ArgumentParser(
        description="Plot 4-vehicle Sepang original track odometry from CSV")
    parser.add_argument("csv_dir", type=Path,
                        help="Folder containing odom_ego.csv ... odom_opp3.csv")
    args = parser.parse_args()
    csv_dir = args.csv_dir.expanduser().resolve()
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.error(
            "matplotlib is required for PNG plots. On Ubuntu: "
            "sudo apt install python3-matplotlib")

    data = {}
    for name in VEHICLES:
        path = csv_dir / f"odom_{name}.csv"
        if not path.is_file():
            parser.error(f"Missing odometry CSV: {path}")
        with path.open(newline="", encoding="utf-8") as fp:
            data[name] = list(csv.DictReader(fp))
        if not data[name]:
            parser.error(f"Empty odometry CSV: {path} (record the race first)")

    # One PNG per chart, four distinct time series per image.
    charts = [
        ("velocidades_4robots.png", "Vehicle speed — Sepang original",
         "elapsed_s", "speed_mps", "Time since recording start (s)",
         "Speed (m/s)"),
        ("orientacion_4robots.png", "Vehicle yaw — Sepang original",
         "elapsed_s", "yaw_deg", "Time since recording start (s)",
         "Yaw (degrees)"),
    ]
    traj_path = csv_dir / "trayectorias_4robots.png"
    fig, ax = plt.subplots(figsize=(11, 8))
    for name in VEHICLES:
        ax.plot([float(row["x_m"]) for row in data[name]],
                [float(row["y_m"]) for row in data[name]],
                label=name.upper(), linewidth=1.3)
        ax.scatter(float(data[name][0]["x_m"]),
                   float(data[name][0]["y_m"]), s=28, marker="o")
    ax.set(title="Odometry — 4 vehicles on original Sepang",
           xlabel="X (m)", ylabel="Y (m)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.35)
    ax.legend()
    fig.tight_layout()
    fig.savefig(traj_path, dpi=180)
    plt.close(fig)
    print(f"Saved: {traj_path}")

    for file_name, title, xfield, yfield, xlabel, ylabel in charts:
        fig, ax = plt.subplots(figsize=(11, 6))
        for name in VEHICLES:
            ax.plot([float(row[xfield]) for row in data[name]],
                    [float(row[yfield]) for row in data[name]],
                    label=name.upper(), linewidth=1)
        ax.set(title=title, xlabel=xlabel, ylabel=ylabel)
        ax.grid(True, alpha=0.35)
        ax.legend()
        fig.tight_layout()
        path = csv_dir / file_name
        fig.savefig(path, dpi=180)
        plt.close(fig)
        print(f"Saved: {path}")


if __name__ == "__main__":
    main()
