#!/usr/bin/env python3
"""Arma el rastro (nav_msgs/Path) de cada odometria para RViz y guarda un CSV de la prueba.

Por defecto (parametro `sources`, "nombre:topic"):
  odometry/local   -> path/local   (ekf_local: lo que usa el robot para seguir lineas)
  odometry/global  -> path/global  (ekf_global, marco map)
  odometry/gps     -> path/gps     (GPS crudo en metros, de navsat_transform)
  odom/unfiltered  -> path/raw     (odometria de ruedas del ESP32)

Para comparar en una prueba si el EKF (ruedas + giroscopio) sigue al GPS: rviz/robot.rviz de lawnbot_bringup
los muestra. robot.launch.py lo lanza con paths:=true (por defecto). Solo agrega una pose si se movio `min_step` [m] o giro `min_yaw` [rad].
"""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node

DEFAULT_SOURCES = ['local:odometry/local', 'global:odometry/global', 'gps:odometry/gps', 'raw:odom/unfiltered']


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_recorder')
        d = self.declare_parameter
        sources = list(d('sources', DEFAULT_SOURCES).value)
        self.max_poses = int(d('max_poses', 5000).value)
        self.min_step = float(d('min_step', 0.02).value)
        self.min_yaw = float(d('min_yaw', 0.05).value)
        csv_dir = d('csv_dir', '~/mow_tests').value
        self.f = None
        if csv_dir:
            out_dir = os.path.expanduser(csv_dir)
            os.makedirs(out_dir, exist_ok=True)
            fname = os.path.join(out_dir, time.strftime('run_%Y%m%d_%H%M%S.csv'))
            self.f = open(fname, 'w', newline='')
            self.w = csv.writer(self.f)
            self.w.writerow(['t', 'source', 'x', 'y', 'yaw'])
            self.get_logger().info(f'Guardando trayectorias en {fname}')

        self.paths = {}
        for entry in sources:
            name, _, topic = entry.partition(':')
            if not topic:
                raise ValueError(f"source '{entry}' invalido: usar 'nombre:topic'")
            self.paths[name] = (Path(), self.create_publisher(Path, f'path/{name}', 10))
            self.create_subscription(Odometry, topic, lambda m, s=name: self.cb(m, s), 10)
        self.get_logger().info('Rastros: ' + ', '.join(f'path/{n}' for n in self.paths))

    def cb(self, msg, src):
        path, pub = self.paths[src]
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = yaw_of(q)
        if path.poses:
            last = path.poses[-1].pose
            dyaw = abs(math.atan2(math.sin(yaw - yaw_of(last.orientation)), math.cos(yaw - yaw_of(last.orientation))))
            if math.hypot(p.x - last.position.x, p.y - last.position.y) < self.min_step and dyaw < self.min_yaw:
                return
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose
        path.header = msg.header
        path.poses.append(ps)
        if len(path.poses) > self.max_poses:
            path.poses.pop(0)
        pub.publish(path)
        if self.f is not None:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.w.writerow([f'{t:.3f}', src, f'{p.x:.3f}', f'{p.y:.3f}', f'{yaw:.4f}'])

    def destroy_node(self):
        if self.f is not None:
            self.f.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = PathRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
