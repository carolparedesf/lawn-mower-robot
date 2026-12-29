#!/usr/bin/env python3
"""Hace de app/bridge en la simulacion: manda el cerco, el modo (con heartbeat) y enciende potential_field.

Solo simulacion (launch/sim_demo.launch.py). Publica:
  /geofence_raw            String JSON del cerco en lat/lon (latched), como la app; el cerco se da en metros del frame map
                           y se convierte con el datum (geofence_node en conversion_mode datum, con el mismo datum)
  /robot_mode              String, heartbeat a 1 Hz (transient_local), como el bridge. 'idle' durante `start_delay` s
  /potential_field/enable  Bool a 1 Hz (el nodo arranca apagado por config)
  /bypass/enable           Bool a 1 Hz (obstacle_bypass, idem)
"""
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from lawnbot_nav.node_utils import spin_with_cleanup
from lawnbot_nav.sim_scenarios import DATUM_LAT, DATUM_LNG, fence_json

LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SimApp(Node):
    def __init__(self):
        super().__init__('sim_app')
        d = self.declare_parameter
        d('mode', 'auto_parallel')
        d('fence', [0.0])                 # [x1, y1, x2, y2, ...] en metros del frame map
        d('datum_lat', DATUM_LAT)
        d('datum_lng', DATUM_LNG)
        d('potential_field', False)
        d('bypass', False)
        d('start_delay', 3.0)             # s en idle antes de pedir el modo (deja arrancar a los nodos y a RViz)
        gp = self.get_parameter
        self.mode = gp('mode').value
        f = [float(v) for v in gp('fence').value]
        self.fence = list(zip(f[0::2], f[1::2]))
        self.pf = bool(gp('potential_field').value)
        self.bypass = bool(gp('bypass').value)
        self.delay = float(gp('start_delay').value)
        self.t0 = self.get_clock().now()

        self.mode_pub = self.create_publisher(String, 'robot_mode', LATCHED)
        self.pf_pub = self.create_publisher(Bool, 'potential_field/enable', 10)
        self.bypass_pub = self.create_publisher(Bool, 'bypass/enable', 10)
        self.fence_pub = self.create_publisher(String, 'geofence_raw', LATCHED)
        if len(self.fence) >= 4:
            self.fence_pub.publish(String(data=fence_json(self.fence, gp('datum_lat').value, gp('datum_lng').value)))
        else:
            self.get_logger().warn('sin cerco (fence necesita al menos 4 puntos x,y): los modos automaticos no arrancan')
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'sim_app: modo {self.mode} en {self.delay:.0f} s, cerco de {len(self.fence)} puntos, '
                               f'potential_field {"on" if self.pf else "off"}')

    def tick(self):
        elapsed = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        self.mode_pub.publish(String(data=self.mode if elapsed >= self.delay else 'idle'))
        self.pf_pub.publish(Bool(data=self.pf))
        self.bypass_pub.publish(Bool(data=self.bypass))

    def shutdown_cleanup(self):
        self.mode_pub.publish(String(data='stop'))


def main(args=None):
    spin_with_cleanup(SimApp, args)


if __name__ == '__main__':
    main()
