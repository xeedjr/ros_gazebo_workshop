#!/usr/bin/env python3
"""RTAB-Map map position -> home-relative NED pose (Phase 2: SITL GPS injection).

Listens to the RTAB-Map TF tree (map -> odom -> base_link), latches the first
valid map->base_link transform as the map origin, and publishes a
geometry_msgs/Pose on ``/rtabmap_gps/ned``:

    ned = origin_ned + R_align * (p_map - p_map_latched)

The bridged pose feeds the vendored ArduPilotPlugin's ``external_position``
input (model xacro arg ``use_external_position:=true``), which reports it to
ArduPilot SITL as the vehicle NED position - so SITL's simulated GPS becomes
the SLAM estimate, mirroring the real-hardware topology (FC flies, ROS
provides the map position as a "fixed GPS"). Attitude is unaffected (still
from the IMU/physics).

The RTAB-Map map frame generally does not coincide with NED. At SLAM start
the map frame is anchored to base_link, and the iris spawns at the world
origin facing gz +x (= east, the world's spherical heading is 0), so the map
axes start out ENU-aligned (x-east, y-north, z-up). ENU -> NED
(x-north, y-east, z-down) is therefore the rotation rpy = (0, 180, -90) deg:
map +x (east) -> NED +y, map +y (north) -> NED +x, map +z (up) -> NED -z.
The old default (0, 180, +90) mirrored the horizontal axes (north/south and
east/west swapped), so the injected GPS moved opposite to the real motion.

``origin_ned`` is only a coarse offset; the vendored ArduPilotPlugin latches
the physics<->external offset once when the first pose arrives, so the
injection is seamless regardless of where the map origin sits relative to the
SITL home. ``align_rpy_deg`` still must be correct (it rotates the motion);
re-calibrate it only if the spawn yaw/geometry changes - verify by comparing
``/mav/fix`` with the drone's actual motion: moving +1 m forward should move
the reported position 1 m along the NED direction the nose points.

Parameters
    map_frame      (str)   default "map"
    base_frame     (str)   default "base_link"
    origin_ned     (float[3]) NED position [m] of the map origin, default [0, 0, 0]
                            (the plugin's offset latch makes this largely moot)
    align_rpy_deg  (float[3]) roll/pitch/yaw [deg] mapping map-frame axes onto
                            NED axes, default [0, 180, -90] (ENU -> NED)
    rate_hz        (double) publish rate, default 10
"""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from tf2_ros import Buffer, TransformListener


def rpy_to_matrix(roll, pitch, yaw):
    """REP-103 roll-pitch-yaw -> rotation matrix R = Rz(yaw)Ry(pitch)Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


class RtabmapGpsNode(Node):

    def __init__(self):
        super().__init__('rtabmap_gps_node')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('origin_ned', [0.0, 0.0, 0.0])
        self.declare_parameter('align_rpy_deg', [0.0, 180.0, -90.0])
        self.declare_parameter('rate_hz', 10.0)

        self._map_frame = self.get_parameter('map_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        origin = self.get_parameter('origin_ned').value
        self._origin_ned = [float(origin[0]), float(origin[1]), float(origin[2])]
        rpy = self.get_parameter('align_rpy_deg').value
        self._rpy = [math.radians(float(rpy[0])),
                     math.radians(float(rpy[1])),
                     math.radians(float(rpy[2]))]
        rate = float(self.get_parameter('rate_hz').value)

        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._p0 = None
        self._pub = self.create_publisher(Pose, '/rtabmap_gps/ned', 10)
        self.create_timer(1.0 / max(rate, 0.1), self._timer_cb)

        self.get_logger().info(
            'rtabmap_gps_node up: %s -> %s, origin_ned=%s, align_rpy_deg=%s'
            % (self._map_frame, self._base_frame, self._origin_ned,
               [math.degrees(a) for a in self._rpy]))

    def _timer_cb(self):
        try:
            tf = self._buffer.lookup_transform(
                self._map_frame, self._base_frame,
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception:
            return  # TF not available yet (RTAB-Map still starting)

        p = tf.transform.translation
        if self._p0 is None:
            self._p0 = (p.x, p.y, p.z)
            self.get_logger().info(
                'latched map origin at base_link (%.3f, %.3f, %.3f); '
                'publishing home-relative NED' % self._p0)

        dx, dy, dz = p.x - self._p0[0], p.y - self._p0[1], p.z - self._p0[2]
        r = self._rpy
        m = rpy_to_matrix(*r)
        ned = [
            self._origin_ned[0] + m[0][0] * dx + m[0][1] * dy + m[0][2] * dz,
            self._origin_ned[1] + m[1][0] * dx + m[1][1] * dy + m[1][2] * dz,
            self._origin_ned[2] + m[2][0] * dx + m[2][1] * dy + m[2][2] * dz,
        ]

        msg = Pose()
        msg.position.x = ned[0]
        msg.position.y = ned[1]
        msg.position.z = ned[2]
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RtabmapGpsNode()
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