#!/usr/bin/env python3
"""Export an ORIGINAL-Sepang four-car ROS 2 bag into 12 useful CSV files.

Reads the recorded bags offline. This script does not send vehicle commands.
Run AFTER stopping "ros2 bag record" with Ctrl+C, so metadata.yaml exists.

By default LiDAR CSV files contain per-scan statistics; the raw bag always
retains every laser ray. Pass --full-lidar to include all ranges in the CSV.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import sys

TOPICS = {
    "ego": {
        "odom": "/ego_racecar/odom", "scan": "/scan", "drive": "/drive"},
    "opp1": {
        "odom": "/opp_racecar/odom", "scan": "/opp_scan", "drive": "/opp_drive"},
    "opp2": {
        "odom": "/opp_racecar2/odom", "scan": "/opp_scan2", "drive": "/opp_drive2"},
    "opp3": {
        "odom": "/opp_racecar3/odom", "scan": "/opp_scan3", "drive": "/opp_drive3"},
}
ODOM_FIELDS = [
    "bag_time_s", "elapsed_s", "ros_stamp_s", "x_m", "y_m", "z_m",
    "yaw_rad", "yaw_deg", "linear_x_mps", "linear_y_mps",
    "speed_mps", "angular_z_radps", "distance_m",
]
SCAN_FIELDS = [
    "bag_time_s", "elapsed_s", "ros_stamp_s", "valid_count", "total_rays",
    "min_range_m", "mean_range_m", "max_range_m",
    "angle_min_rad", "angle_max_rad", "angle_increment_rad",
]
DRIVE_FIELDS = [
    "bag_time_s", "elapsed_s", "ros_stamp_s", "command_speed_mps",
    "steering_angle_rad", "acceleration_mps2", "jerk_mps3",
]


def ros_stamp_s(header):
    stamp = header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    p = argparse.ArgumentParser(
        description="Convert four-car ROSBAG 2 data to odometry, LiDAR and drive CSV.")
    p.add_argument("bag", type=Path, help="Directory with ROSBAG metadata.yaml")
    p.add_argument("--full-lidar", action="store_true",
                   help="Store every LiDAR range as a semicolon-delimited column (large CSV).")
    args = p.parse_args()
    bag = args.bag.expanduser().resolve()
    if not (bag / "metadata.yaml").is_file():
        p.error(f"ROSBAG metadata.yaml not found in {bag}; stop recording first.")

    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from ackermann_msgs.msg import AckermannDriveStamped
    except ImportError as exc:
        p.error(f"Missing ROS 2 Python library: {exc}. Source ROS 2 Humble first.")

    msg_classes = {
        "odom": Odometry, "scan": LaserScan, "drive": AckermannDriveStamped}
    lookup = {
        topic: (vehicle, kind)
        for vehicle, kinds in TOPICS.items() for kind, topic in kinds.items()
    }

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    available = {item.name: item.type for item in reader.get_all_topics_and_types()}
    found = [t for t in lookup if t in available]
    if not found:
        p.error("The bag does not contain any expected four-car telemetry topics.")

    out = bag.parent / "CSV"
    out.mkdir(parents=True, exist_ok=True)
    files = {}
    writers = {}
    counts = {t: 0 for t in lookup}
    odom_prev = {}
    distances = {name: 0.0 for name in TOPICS}
    for name in TOPICS:
        for kind in ("odom", "scan", "drive"):
            if TOPICS[name][kind] not in available:
                continue  # Light recording intentionally omits LiDAR topics.
            f = (out / f"{kind}_{name}.csv").open(
                "w", encoding="utf-8", newline="")
            files[name, kind] = f
            writer = csv.writer(f)
            header = {"odom": ODOM_FIELDS, "scan": SCAN_FIELDS,
                      "drive": DRIVE_FIELDS}[kind].copy()
            if kind == "scan" and args.full_lidar:
                header.append("ranges_m")
            writer.writerow(header)
            writers[name, kind] = writer

    first_ns = None
    try:
        while reader.has_next():
            topic, raw, stamp_ns = reader.read_next()
            if first_ns is None:
                first_ns = stamp_ns
            if topic not in lookup:
                continue
            name, kind = lookup[topic]
            try:
                msg = deserialize_message(raw, msg_classes[kind])
            except Exception as exc:
                print(f"WARNING: Could not decode {topic}: {exc}", file=sys.stderr)
                continue
            t = stamp_ns * 1e-9
            elapsed = (stamp_ns - first_ns) * 1e-9
            prefix = [f"{t:.6f}", f"{elapsed:.6f}",
                      f"{ros_stamp_s(msg.header):.6f}"]
            if kind == "odom":
                pose = msg.pose.pose
                q = pose.orientation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                v = msg.twist.twist
                xy = (pose.position.x, pose.position.y)
                previous = odom_prev.get(name)
                if previous:
                    jump = math.hypot(xy[0] - previous[0], xy[1] - previous[1])
                    if jump <= 20.0:  # ignore simulator resets / teleportations
                        distances[name] += jump
                odom_prev[name] = xy
                row = prefix + [
                    f"{pose.position.x:.6f}", f"{pose.position.y:.6f}",
                    f"{pose.position.z:.6f}", f"{yaw:.6f}",
                    f"{math.degrees(yaw):.4f}", f"{v.linear.x:.6f}",
                    f"{v.linear.y:.6f}",
                    f"{math.hypot(v.linear.x, v.linear.y):.6f}",
                    f"{v.angular.z:.6f}", f"{distances[name]:.4f}",
                ]
            elif kind == "drive":
                d = msg.drive
                row = prefix + [
                    f"{d.speed:.6f}", f"{d.steering_angle:.6f}",
                    f"{d.acceleration:.6f}", f"{d.jerk:.6f}",
                ]
            else:
                readings = [float(x) for x in msg.ranges
                            if math.isfinite(x) and x >= msg.range_min
                            and x <= msg.range_max]
                row = prefix + [
                    len(readings), len(msg.ranges),
                    f"{min(readings):.6f}" if readings else "",
                    f"{sum(readings)/len(readings):.6f}" if readings else "",
                    f"{max(readings):.6f}" if readings else "",
                    f"{msg.angle_min:.6f}", f"{msg.angle_max:.6f}",
                    f"{msg.angle_increment:.6f}",
                ]
                if args.full_lidar:
                    row.append(";".join(f"{float(x):.6g}" for x in msg.ranges))
            writers[name, kind].writerow(row)
            counts[topic] += 1
    finally:
        for f in files.values():
            f.close()

    print(f"CSV export completed: {out}")
    for vehicle in TOPICS:
        print("  " + vehicle + ": " + ", ".join(
            f"{kind}={counts[TOPICS[vehicle][kind]]}"
            for kind in ("odom", "scan", "drive")))
    missing = [t for t, count in counts.items() if t in available and count == 0]
    if missing:
        print("WARNING: No messages captured on: " + ", ".join(missing))
    skipped = [t for t in lookup if t not in available]
    if skipped:
        print("Not recorded (light mode or absent topics): " + ", ".join(skipped))
    print("Next: python3 scripts/plot_part3_4cars_odometry.py " + str(out))
    print("Upload the raw 'rosbag' directory to Drive/ROSBAG,")
    print("and CSV files plus plots to Drive/CSV. No large data goes into GitHub.")


if __name__ == "__main__":
    main()
