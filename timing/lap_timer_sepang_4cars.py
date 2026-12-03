#!/usr/bin/env python3
"""Independent 10-lap counters for four F1TENTH cars (ROS 2 Humble).

Start this program before releasing the four-car start gate.
Laps use odometry, elapsed time, travel distance and initial heading.
The timer does not detect collisions or command the cars.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

TOPICS = {
    'ego': '/ego_racecar/odom',
    'opp1': '/opp_racecar/odom',
    'opp2': '/opp_racecar2/odom',
    'opp3': '/opp_racecar3/odom',
}

@dataclass
class State:
    name: str
    path: Path
    handle: object
    writer: object
    start_x: float | None = None
    start_y: float | None = None
    start_yaw: float | None = None
    previous_xy: tuple[float, float] | None = None
    armed: bool = False
    race_started: bool = False
    lap_start: float = 0.0
    race_start: float = 0.0
    lap_distance: float = 0.0
    count: int = 0
    best: float = float('inf')
    finished: bool = False
    latest_odom: float = 0.0


class FourLapCounter(Node):
    START_RADIUS = 2.0
    REARM_RADIUS = 5.0
    MIN_LAP_DISTANCE = 400.0
    MIN_LAP_SECONDS = 20.0
    START_MOVEMENT = 0.4
    TELEPORT_THRESHOLD = 20.0

    def __init__(self):
        super().__init__('sepang_4cars_lap_timer')
        self.total_laps = int(self.declare_parameter('total_laps', 10).value)
        if not 1 <= self.total_laps <= 100:
            raise ValueError('total_laps must be 1..100')
        run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.folder = Path(__file__).resolve().parents[1] / 'results' / '4cars_laps' / run_id
        self.folder.mkdir(parents=True, exist_ok=True)
        self.cars = {}
        self.callbacks = []
        for name, topic in TOPICS.items():
            path = self.folder / f'lap_results_{name}.csv'
            handle = path.open('w', encoding='utf-8', newline='')
            writer = csv.writer(handle)
            writer.writerow(('lap','lap_time_s','best_lap_s','elapsed_time_s','lap_distance_m'))
            handle.flush()
            self.cars[name] = State(name=name, path=path, handle=handle, writer=writer)
            self.callbacks.append(self.create_subscription(
                Odometry, topic, lambda msg, key=name: self.odom_callback(key, msg), 10))
            self.get_logger().info(f'{name}: {topic} -> {path}')
        self.summary_path = self.folder / 'resumen_4cars.csv'
        self.get_logger().info('READY: All four lap timers are waiting for the cars to start.')
        self.get_logger().info(f'Results folder: {self.folder}')
        self.health = self.create_timer(8.0, self.status)

    @staticmethod
    def yaw(q):
        return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def odom_callback(self, name, msg):
        st = self.cars[name]
        if st.finished:
            return
        now = time.monotonic()
        st.latest_odom = now
        p = msg.pose.pose.position
        x, y = float(p.x), float(p.y)
        heading = self.yaw(msg.pose.pose.orientation)
        if not all(map(math.isfinite, (x, y, heading))):
            return
        if st.start_x is None:
            st.start_x, st.start_y, st.start_yaw = x, y, heading
            st.previous_xy = (x, y)
            self.get_logger().info(f'{name.upper()} starting position x={x:.2f} y={y:.2f}')
            return
        px, py = st.previous_xy
        jump = math.hypot(x-px, y-py)
        st.previous_xy = (x, y)
        if jump > self.TELEPORT_THRESHOLD:
            st.armed = False
            self.get_logger().warn(
                f'{name.upper()}: odometry jump detected; restart the lap timer if you reset the simulator.')
            return
        dist_origin = math.hypot(x-st.start_x, y-st.start_y)
        if not st.race_started:
            if dist_origin < self.START_MOVEMENT:
                return
            st.race_started = True
            st.race_start = now
            st.lap_start = now
            self.get_logger().info(f'{name.upper()}: TIMER STARTED')
        st.lap_distance += jump
        if dist_origin >= self.REARM_RADIUS:
            st.armed = True
        if not st.armed or dist_origin > self.START_RADIUS:
            return
        elapsed = now - st.lap_start
        heading_agreement = math.cos(heading - st.start_yaw)
        if (elapsed < self.MIN_LAP_SECONDS or st.lap_distance < self.MIN_LAP_DISTANCE
                or heading_agreement < 0):
            return
        st.count += 1
        st.best = min(st.best, elapsed)
        total = now - st.race_start
        st.writer.writerow((st.count,f'{elapsed:.3f}',f'{st.best:.3f}',
                           f'{total:.3f}',f'{st.lap_distance:.2f}'))
        st.handle.flush()
        self.get_logger().info(
            f'{name.upper()} LAP {st.count}/{self.total_laps} '
            f'| Lap Time={elapsed:.2f}s | Best Lap={st.best:.2f}s '
            f'| Total={total:.2f}s')
        st.lap_start = now
        st.lap_distance = 0.0
        st.armed = False
        if st.count == self.total_laps:
            st.finished = True
            self.get_logger().info(f'{name.upper()} FINISHED {self.total_laps}/{self.total_laps}')
            if all(c.finished for c in self.cars.values()):
                self.save_summary()
                self.get_logger().info('ALL FOUR VEHICLES COMPLETED 10 LAPS. CSV files saved.')

    def save_summary(self):
        with self.summary_path.open('w', encoding='utf-8', newline='') as fp:
            w = csv.writer(fp)
            w.writerow(('vehicle','laps','required_laps','best_lap_s','finish_total_s','csv'))
            for st in self.cars.values():
                with st.path.open('r', encoding='utf-8', newline='') as infile:
                    rows = list(csv.DictReader(infile))
                final = rows[-1] if rows else {}
                w.writerow((st.name,st.count,self.total_laps,
                            final.get('best_lap_s',''),final.get('elapsed_time_s',''),st.path.name))

    def status(self):
        now = time.monotonic()
        statuses = []
        for st in self.cars.values():
            if st.latest_odom == 0 or now - st.latest_odom > 2:
                statuses.append(f'{st.name} NO ODOMETRY')
            else:
                statuses.append(f'{st.name} {st.count}/{self.total_laps}')
        self.get_logger().info('PROGRESS: ' + ' | '.join(statuses))

    def destroy_node(self):
        self.save_summary()
        for st in self.cars.values():
            st.handle.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = FourLapCounter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
