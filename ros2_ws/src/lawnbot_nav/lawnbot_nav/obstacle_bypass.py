#!/usr/bin/env python3
"""Rodeo de obstaculos sobre la ruta con el lidar del costado (ver bypass_logic.py) en /cmd_vel_bypass.

Solo en auto_parallel (parametro `modes`) y solo con el seguidor en RUNNING. Arranca apagado (`enabled: false`): se
enciende con el parametro o con /bypass/enable (Bool). Entrada de twist_mux de prioridad 65 (sobre potential_field):
mientras rodea manda el; en reposo no publica nada y el seguidor sigue al mando. Publica /bypass/active (Bool, 10 Hz),
que el seguidor usa para no contar el rodeo como falta de avance, /bypass/rejoin (Float32, metros a lo largo de la ruta
donde la retomo: el seguidor salta los waypoints que quedaron atras), /bypass/status y alertas por /nav/alert_in.
"""
import math
import time
from dataclasses import fields

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

from lawnbot_nav.bypass_logic import BypassCore, BypassInputs, BypassParams
from lawnbot_nav.node_utils import spin_with_cleanup
from lawnbot_nav.sensor_cache import BUMPER_FRONT, SONARS, SensorCache
from lawnbot_nav.tf_utils import lookup_pose

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
MODE_STALE_S = 3.0
PARAM_FIELDS = tuple(f.name for f in fields(BypassParams))


class ObstacleBypass(Node):
    def __init__(self):
        super().__init__('obstacle_bypass')
        d = self.declare_parameter
        d('enabled', False)
        d('rate_hz', 20.0)
        d('modes', ['auto_parallel'])
        d('output_topic', 'cmd_vel_bypass')
        d('sonar_topic_prefix', 'sonar')
        d('lidar_topic', 'tfmini/range')
        d('sensor_timeout', 1.0)
        d('lidar_timeout', 0.5)
        d('frame_id', 'map')                   # frame de la ruta (/follower/path)
        d('base_frame', 'base_footprint')
        d('pose_timeout', 0.5)
        defaults = BypassParams()
        for f in PARAM_FIELDS:
            d(f, getattr(defaults, f))
        gp = self.get_parameter
        self.core = BypassCore(BypassParams(**{f: gp(f).value for f in PARAM_FIELDS}))
        self.enabled = bool(gp('enabled').value)
        self.modes = tuple(gp('modes').value)
        self.t_sensor = gp('sensor_timeout').value
        self.t_lidar = gp('lidar_timeout').value
        self.frame_id, self.base_frame = gp('frame_id').value, gp('base_frame').value
        self.pose_timeout = gp('pose_timeout').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cache = SensorCache()
        self.active_mode, self.mode_time = None, 0.0
        self.follower_state = ''
        self.was_active = False
        self.zeros_pending = 0
        self.last_status, self.last_status_pub = None, 0.0
        self.last_alert = None

        self.pub = self.create_publisher(Twist, gp('output_topic').value, 10)
        self.active_pub = self.create_publisher(Bool, 'bypass/active', 10)
        self.status_pub = self.create_publisher(String, 'bypass/status', 10)
        self.alert_pub = self.create_publisher(String, 'nav/alert_in', 10)
        self.rejoin_pub = self.create_publisher(Float32, 'bypass/rejoin', 10)
        prefix = gp('sonar_topic_prefix').value
        for s in SONARS:
            self.create_subscription(Range, f'{prefix}/{s}', lambda m, s=s: self.on_range(f'sonar/{s}', m),
                                     qos_profile_sensor_data)
        self.create_subscription(Range, gp('lidar_topic').value, lambda m: self.on_range('lidar', m),
                                 qos_profile_sensor_data)
        for b in BUMPER_FRONT:
            self.create_subscription(Bool, b, lambda m, b=b: self.cache.set(b, 1.0 if m.data else 0.0, time.monotonic()),
                                     qos_profile_sensor_data)
        self.create_subscription(Float32, 'geofence/distance_to_edge',
                                 lambda m: self.cache.set('edge', m.data, time.monotonic()), 10)
        self.create_subscription(String, 'nav/active_mode', self.on_mode, LATCHED)
        self.create_subscription(String, 'follower/state', lambda m: setattr(self, 'follower_state', m.data), LATCHED)
        self.create_subscription(Path, 'follower/path', self.on_path, LATCHED)
        self.create_subscription(Bool, 'bypass/enable', self.on_enable, 10)
        self.create_timer(1.0 / gp('rate_hz').value, self.tick)
        self.get_logger().info(f'obstacle_bypass listo: {"encendido" if self.enabled else "apagado"}, '
                               f'modos {list(self.modes)}, distancia al obstaculo {self.core.p.target_distance} m')

    def on_range(self, name, msg):
        if math.isfinite(msg.range) and msg.range > 0.0:
            self.cache.set(name, msg.range, time.monotonic())

    def on_mode(self, msg):
        self.active_mode, self.mode_time = msg.data, time.monotonic()

    def on_path(self, msg):
        self.core.set_route([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def on_enable(self, msg):
        if bool(msg.data) != self.enabled:
            self.enabled = bool(msg.data)
            self.get_logger().info('activado' if self.enabled else 'desactivado')

    def inputs(self, now):
        t = self.t_sensor
        pose = lookup_pose(self, self.tf_buffer, self.frame_id, self.base_frame, self.pose_timeout)
        following = (self.enabled and self.active_mode in self.modes and now - self.mode_time <= MODE_STALE_S
                     and self.follower_state == 'RUNNING')
        return BypassInputs(
            following=following,
            center=self.cache.get('sonar/center', now, t), left=self.cache.get('sonar/left', now, t),
            right=self.cache.get('sonar/right', now, t),
            front_bumper=self.cache.pressed(BUMPER_FRONT, now, t),
            lidar=self.cache.get('lidar', now, self.t_lidar), lidar_stamp=self.cache.stamp('lidar'),
            pose=None if pose is None else (pose.x, pose.y, pose.yaw),
            edge_distance=self.cache.get('edge', now, t))

    def tick(self):
        now = time.monotonic()
        prev = self.core.state
        cmd = self.core.update(self.inputs(now), now)
        if self.core.state != prev:
            self.get_logger().info(f'{prev} -> {self.core.state}')
        if self.core.rejoin_s is not None:   # volvio a la ruta: el seguidor salta los waypoints que quedaron atras
            self.rejoin_pub.publish(Float32(data=float(self.core.rejoin_s)))
            self.get_logger().info(f'de vuelta en la ruta (a {self.core.rejoin_s:.1f} m del inicio)')
            self.core.rejoin_s = None
        if cmd is not None:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(cmd[0]), float(cmd[1])
            self.pub.publish(msg)
            self.zeros_pending = 2
        elif self.zeros_pending > 0:         # al soltar: un par de ceros y silencio (twist_mux vuelve al seguidor)
            self.zeros_pending -= 1
            self.pub.publish(Twist())
        self.active_pub.publish(Bool(data=self.core.active))
        status = self.core.state if self.enabled else 'off'
        if status != self.last_status or now - self.last_status_pub >= 1.0:
            self.last_status, self.last_status_pub = status, now
            self.status_pub.publish(String(data=status))
        if self.core.alert != self.last_alert:
            self.last_alert = self.core.alert
            if self.core.alert:
                self.get_logger().warn(f'alerta: {self.core.alert}')
            self.alert_pub.publish(String(data=f'bypass:{self.core.alert or "none"}'))

    def shutdown_cleanup(self):
        self.pub.publish(Twist())
        self.active_pub.publish(Bool(data=False))


def main(args=None):
    spin_with_cleanup(ObstacleBypass, args)


if __name__ == '__main__':
    main()
