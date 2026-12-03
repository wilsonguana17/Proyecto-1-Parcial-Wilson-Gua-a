#!/usr/bin/env python3
"""Synchronized start of four F1TENTH V3.9 controllers (ROS 2 Humble).

Each independent controller drives a *private* raw command topic. A common
ROS 2 gate holds the four actual drive topics at zero until all controllers
publish fresh commands and the four odometry streams are available. The gate
then releases all four in one timer cycle, with a shared gradual speed ramp.

This synchronizes departure; it does not guarantee safe overtaking or 10 laps.
Run ONLY with the four-vehicle simulator; stop any previously launched
controllers first, to avoid competing publishers on drive topics.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry


ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / 'controllers' / 'gap_follow_sepang_v39.py'
CARS = (
    # name, scan, odom, drive, maximum speed (m/s)
    ('ego', '/scan', '/ego_racecar/odom', '/drive', 6.0),
    ('opp1', '/opp_scan', '/opp_racecar/odom', '/opp_drive', 4.5),
    ('opp2', '/opp_scan2', '/opp_racecar2/odom', '/opp_drive2', 4.8),
    ('opp3', '/opp_scan3', '/opp_racecar3/odom', '/opp_drive3', 5.0),
)


class SynchronizedGate(Node):
    def __init__(self, manual: bool, acceleration: float, speeds: dict[str, float]) -> None:
        super().__init__('sepang_fourcars_start_gate')
        self.manual = manual
        self.acceleration = acceleration
        self.speeds = speeds
        self.launch_time = time.monotonic()
        self.last_tick = self.launch_time
        self.last_status = 0.0
        self.ready_since = None
        self.start_requested = not manual
        self.running = False
        self.failed = False
        self.raw_commands = {}
        self.command_times = {}
        self.odom_times = {}
        self.current_speed = {name: 0.0 for name, *_ in CARS}
        self.drive_publishers = {}
        self.topic_subscriptions = []
        self.children = []
        self.log_files = []
        self.log_dir = ROOT / 'results' / '4cars_logs' / datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log_dir.mkdir(parents=True, exist_ok=True)
        for name, _, odom_topic, drive_topic, _ in CARS:
            raw_topic = f'/fourcars/raw/{name}'
            self.drive_publishers[name] = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
            self.topic_subscriptions.append(self.create_subscription(
                AckermannDriveStamped, raw_topic,
                lambda msg, key=name: self.on_command(key, msg), 10))
            self.topic_subscriptions.append(self.create_subscription(
                Odometry, odom_topic,
                lambda msg, key=name: self.on_odometry(key), 10))
        self.timer = self.create_timer(0.05, self.tick)  # 20 Hz common departure
        self.get_logger().info('Four-car synchronized start | waiting for 4 controllers + 4 odometries')
        self.get_logger().info(f'Controller logs: {self.log_dir}')

    def on_command(self, name: str, msg: AckermannDriveStamped) -> None:
        self.raw_commands[name] = msg
        self.command_times[name] = time.monotonic()

    def on_odometry(self, name: str) -> None:
        self.odom_times[name] = time.monotonic()

    def start_controllers(self) -> None:
        if not CONTROLLER.is_file():
            raise FileNotFoundError(f'Controller not found: {CONTROLLER}')
        for name, scan_topic, odom_topic, _, _ in CARS:
            max_speed = self.speeds[name]
            raw_topic = f'/fourcars/raw/{name}'
            args = [
                sys.executable, '-u', str(CONTROLLER),
                '--ros-args',
                '-r', f'__node:=ftg_fourcars_{name}',
                '-r', f'/scan:={scan_topic}',
                '-r', f'/ego_racecar/odom:={odom_topic}',
                '-r', f'/drive:={raw_topic}',
                '-p', f'max_speed:={max_speed}',
                '-p', 'accel_limit:=3.0',
                '-p', 'pass_enabled:=false',
            ]
            logfile = (self.log_dir / f'{name}.log').open('w', encoding='utf-8')
            self.log_files.append(logfile)
            child = subprocess.Popen(args, cwd=ROOT, stdout=logfile,
                                     stderr=subprocess.STDOUT)
            self.children.append((name, child))
            self.get_logger().info(
                f'{name.upper():4s} | speed <= {max_speed:.1f} m/s | '
                f'{scan_topic} + {odom_topic} -> {raw_topic} -> gate')

    def ready_names(self, now: float) -> list[str]:
        return [name for name, *_ in CARS
                if now - self.command_times.get(name, -math.inf) < 0.6
                and now - self.odom_times.get(name, -math.inf) < 0.6]

    def publish_command(self, name: str, speed: float, steer: float,
                        stamp) -> None:
        msg = AckermannDriveStamped()
        msg.header.stamp = stamp
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.drive_publishers[name].publish(msg)

    def stop_all(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for name, *_ in CARS:
            self.publish_command(name, 0.0, 0.0, stamp)
            self.current_speed[name] = 0.0

    def tick(self) -> None:
        now = time.monotonic()
        dt = min(0.15, max(0.0, now - self.last_tick))
        self.last_tick = now
        for name, proc in self.children:
            code = proc.poll()
            if code is not None and not self.failed:
                self.failed = True
                self.running = False
                self.get_logger().error(
                    f'{name.upper()} controller exited with code {code}; '
                    f'four cars stopped. Check {self.log_dir / (name + ".log")}')

        ready = self.ready_names(now)
        if not self.running:
            self.stop_all()
            if self.failed:
                return
            if len(ready) == 4:
                if self.ready_since is None:
                    self.ready_since = now
                if self.start_requested and now - self.ready_since >= 0.7:
                    self.running = True
                    self.get_logger().info(
                        'START! All four drive topics released in one 20 Hz cycle.')
            else:
                self.ready_since = None
            if not self.running and now - self.last_status >= 3.0:
                self.last_status = now
                self.get_logger().info(
                    f'Ready {len(ready)}/4: {", ".join(ready) or "none"}. '
                    + ('Press Enter to release.' if self.manual else 'Automatic start when all are ready.'))
            if not self.running:
                return

        stamp = self.get_clock().now().to_msg()
        for name, *_ in CARS:
            if name not in ready:
                # If a controller loses recent data, fail safe for that vehicle.
                self.publish_command(name, 0.0, 0.0, stamp)
                self.current_speed[name] = 0.0
                continue
            drive = self.raw_commands[name].drive
            target = max(0.0, float(drive.speed)) if math.isfinite(drive.speed) else 0.0
            steer = float(drive.steering_angle) if math.isfinite(drive.steering_angle) else 0.0
            # Speed rises smoothly after the common green light; braking is immediate.
            speed = min(target, self.current_speed[name] + self.acceleration * dt)
            self.current_speed[name] = speed
            self.publish_command(name, speed, steer, stamp)

    def cleanup(self) -> None:
        if rclpy.ok():
            for _ in range(3):
                self.stop_all()
                time.sleep(0.04)
        for _, child in self.children:
            if child.poll() is None:
                child.terminate()
        for _, child in self.children:
            if child.poll() is None:
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    child.kill()
        for handle in self.log_files:
            handle.close()


def main() -> None:
    parser = argparse.ArgumentParser(description='Start 4 V3.9 cars together behind a ROS drive gate')
    parser.add_argument('--manual', action='store_true',
                        help='Wait for Enter after all controllers are ready')
    parser.add_argument('--accel', type=float, default=2.5,
                        help='Acceleration of synchronized release in m/s^2 (default: 2.5)')
    for car, _, _, _, speed in CARS:
        parser.add_argument(f'--{car}-speed', type=float, default=speed,
                            help=f'Maximum speed for {car} in m/s (default: {speed})')
    args = parser.parse_args()
    if not math.isfinite(args.accel) or args.accel <= 0:
        parser.error('--accel must be positive and finite')
    speeds = {car: getattr(args, f'{car}_speed') for car, *_ in CARS}
    for name, speed in speeds.items():
        if not math.isfinite(speed) or not 1.0 <= speed <= 12.0:
            parser.error(f'{name} speed must be between 1 and 12 m/s')
    # Keep the ROS context alive during Ctrl+C cleanup so the gate can
    # send zero-speed commands before stopping controller processes.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    gate = SynchronizedGate(args.manual, args.accel, speeds)
    try:
        gate.start_controllers()
        if args.manual:
            import threading
            def await_enter():
                try:
                    input('\nWhen all four cars are stationary in RViz, press Enter to start all: ')
                    gate.start_requested = True
                except EOFError:
                    gate.get_logger().warn('No console input; use auto-start by omitting --manual.')
            threading.Thread(target=await_enter, daemon=True).start()
        rclpy.spin(gate)
    except KeyboardInterrupt:
        pass
    finally:
        gate.cleanup()
        gate.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()