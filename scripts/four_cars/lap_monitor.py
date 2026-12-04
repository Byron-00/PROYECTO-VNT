#!/usr/bin/env python3
"""Small read-only race dashboard, using explicit terminal row positions."""
import argparse
import json
import math
import shutil
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

NS = {'blue': 'ego_racecar', 'orange': 'opp_racecar',
      'green': 'opp2_racecar', 'purple': 'opp3_racecar'}
COLORS = {'blue': 94, 'orange': 33, 'green': 92, 'purple': 95}

def timer(seconds):
    minutes, seconds = divmod(int(max(0, seconds)), 60)
    return f'{minutes:02}:{seconds:02}'

def dashboard(car, status, speed, columns, rows):
    data = status['cars'][car]
    count = int(data['laps'])
    times = [float(lap['simulation_seconds']) for lap in data['lap_times']]
    current = float(data.get('current_lap_simulation_seconds', 0))
    total = sum(times) + (current if count < 10 else 0)
    velocity = '--' if status['phase'] in ('COMPLETE', 'FAILED') else f'{speed:.2f}'
    lines = [f'{car.upper()}  {count}/10 LAPS',
             f'SPEED  {velocity} m/s', f'TOTAL  {timer(total)}',
             f'LAP {count+1:02} {timer(current)}' if count < 10 else '10 LAPS COMPLETED']
    if status['phase'] == 'FAILED':
        lines.append('RACE STOPPED')
    entries = [f'L{i+1:02} {timer(t)}' for i, t in enumerate(times)]
    width = max(1, columns - 1)
    # All ten individual times fit in five rows on a 24-column terminal.
    if width >= 20:
        history = ['  '.join(entries[i:i+2]) for i in range(0, len(entries), 2)]
    else:
        history = entries
    available = max(0, rows - 1 - len(lines))
    if available:
        lines.extend(history[-available:])
    return [line[:width] for line in lines[:max(1, rows-1)]]

class Monitor(Node):
    def __init__(self, car):
        super().__init__('lap_monitor_' + car)
        self.car, self.status, self.speed = car, None, 0.0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_sub = self.create_subscription(String, '/four_car/status', self.receive, qos)
        self.odom_sub = self.create_subscription(Odometry, '/' + NS[car] + '/odom', self.odom, 5)
        self.refresh = self.create_timer(0.2, self.render)
        if sys.stdout.isatty():
            sys.stdout.write('\033[?1049h\033[?25l\033[2J')
            sys.stdout.flush()

    def receive(self, msg):
        self.status = json.loads(msg.data)
        if not sys.stdout.isatty():
            self.render()

    def odom(self, msg):
        v = msg.twist.twist.linear
        self.speed = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)

    def render(self):
        columns, rows = shutil.get_terminal_size((28, 14))
        lines = dashboard(self.car, self.status, self.speed, columns, rows) if self.status else [self.car.upper(), 'Waiting for data...']
        if not sys.stdout.isatty():
            return
        # Explicit coordinates avoid newline/emoji-width and stale-text artifacts.
        output = [f'\033[1;{COLORS[self.car]}m']
        for row in range(1, rows):
            output.append(f'\033[{row};1H\033[2K')
            if row <= len(lines):
                output.append(lines[row-1])
        output.append('\033[0m')
        sys.stdout.write(''.join(output))
        sys.stdout.flush()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--car', required=True, choices=list(NS))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Monitor(args.car)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if sys.stdout.isatty():
            sys.stdout.write('\033[0m\033[?25h\033[?1049l')
            sys.stdout.flush()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
