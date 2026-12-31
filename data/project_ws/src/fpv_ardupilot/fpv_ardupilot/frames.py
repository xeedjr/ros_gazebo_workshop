#!/usr/bin/env python3
"""Shared map-frame -> home-relative NED transform helper.

Extracted from ``rtabmap_gps_node`` (TRUE_3D_NAVIGATION_PLAN.md C3) so the SLAM
GPS injection and the ``mavlink_cmd_node`` 3-D trajectory executor apply the
*identical* frame math:

    ned = origin_ned + R_align * (p_map - p_map_latched)

``p_map_latched`` is the first valid ``map -> base_link`` position seen; both
consumers latch it from the same TF stream, so LOCAL_NED command setpoints land
in exactly the frame the ArduPilot EKF uses for the injected SLAM position
(plan section 2.2). ``align_rpy_deg`` default ``[0, 180, -90]`` is ENU -> NED
(map +x east -> NED +y, map +y north -> NED +x, map +z up -> NED -z).

This module is deliberately free of ROS imports so the math can be unit-tested
standalone.
"""

import math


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


class MapToNed:
    """Latches a map-frame origin and converts map positions to home-relative NED.

    Typical use::

        xform = MapToNed(origin_ned=(0, 0, 0), align_rpy_deg=(0, 180, -90))
        # once, on the first valid map->base_link transform:
        xform.latch((px, py, pz))
        # thereafter, for any map-frame point:
        ned = xform.to_ned((x, y, z))

    The latch is first-write-wins: ``latch`` only records the origin when none
    is set yet, matching the original ``rtabmap_gps_node`` behaviour. Call
    ``reset`` to re-latch after a SLAM map reset.
    """

    def __init__(self, origin_ned=(0.0, 0.0, 0.0),
                 align_rpy_deg=(0.0, 180.0, -90.0)):
        self.origin_ned = tuple(float(v) for v in origin_ned)
        self.align_rpy_deg = tuple(float(v) for v in align_rpy_deg)
        self._R = rpy_to_matrix(*[math.radians(a) for a in self.align_rpy_deg])
        self._p0 = None  # latched map-frame origin (x, y, z)

    @property
    def latched(self):
        """True once the map origin has been latched."""
        return self._p0 is not None

    @property
    def p0(self):
        """The latched map-frame origin ``(x, y, z)``, or None."""
        return self._p0

    def reset(self):
        """Clear the latched origin (e.g. after a SLAM map reset)."""
        self._p0 = None

    def latch(self, p_map):
        """Latch ``p_map`` as the map origin if not already latched.

        Returns True if this call performed the latch, False otherwise.
        """
        if self._p0 is None:
            self._p0 = (float(p_map[0]), float(p_map[1]), float(p_map[2]))
            return True
        return False

    def to_ned(self, p_map):
        """Map-frame position -> home-relative NED. None if not latched."""
        if self._p0 is None:
            return None
        dx = p_map[0] - self._p0[0]
        dy = p_map[1] - self._p0[1]
        dz = p_map[2] - self._p0[2]
        R = self._R
        o = self.origin_ned
        return (
            o[0] + R[0][0] * dx + R[0][1] * dy + R[0][2] * dz,
            o[1] + R[1][0] * dx + R[1][1] * dy + R[1][2] * dz,
            o[2] + R[2][0] * dx + R[2][1] * dy + R[2][2] * dz,
        )

    def to_ned_velocity(self, v_map):
        """Map-frame velocity -> NED velocity (rotation only; no latch needed)."""
        R = self._R
        return (
            R[0][0] * v_map[0] + R[0][1] * v_map[1] + R[0][2] * v_map[2],
            R[1][0] * v_map[0] + R[1][1] * v_map[1] + R[1][2] * v_map[2],
            R[2][0] * v_map[0] + R[2][1] * v_map[1] + R[2][2] * v_map[2],
        )
