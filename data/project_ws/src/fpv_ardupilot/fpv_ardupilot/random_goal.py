#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
random_goal -- rejection sampler for random, collision-free goal poses in the
ArduPilot SITL world (ros_gz_example_gazebo/worlds/ardupilot.sdf).

Strategy
--------
The world is STATIC and fully described by ardupilot.sdf, so candidate goals
are sampled uniformly and rejected if the drone's clearance sphere would touch
anything (ground included). The known geometry -- not the live OctoMap -- is
the source of truth: the octree is blind to the thin columns until close
approach (see TRUE_3D_NAVIGATION_PLAN.md), so it must not gate goal placement.
Path safety remains the planner's job (traj3d_audit verifies flown
trajectories); this sampler only guarantees the GOAL POINT itself is free.

Frames
------
World frame : Gazebo world "demo" coordinates (where ardupilot.sdf places
              everything). Ground plane at z = 0.
Map frame   : RTAB-Map / Nav2 / /nav/goal frame, latched to the drone spawn:
              map_x = world_x + MAP_OFFSET_X, map_y = world_y,
              map_z = world_z + MAP_OFFSET_Z
              (spawn world (-2, 0, 0.25) -> map ~(0, 0, 0.005)).
Goal z      : /nav/goal position.z is ALTITUDE AGL (nav_goal_node convention).
              Ground is world z = 0, so AGL == world z: no z conversion is
              needed, only the x shift when emitting a map-frame goal.

Obstacles (world frame, transcribed from ardupilot.sdf):
  column_field        400 cylinders r=0.15, z [0, 10], axes on a 2 m grid at
                      odd coords -19..19 (20x20, centred on the world origin)
  nav_test_obstacles  S1 wall  box 0.3x4.0x2.6 @ (2.0, 0.0)    z [0.0, 2.6]
                      S2 beam  box 0.3x3.0x0.3 @ (3.0, 3.5)    z [2.3, 2.6]
                      S3 pole  cyl   r=0.3      @ (3.0, -4.0)  z [0.0, 4.0]
                      C6 box   0.8 cube         @ (4.5, 0.0)   z [0.0, 0.8]
  cube_grid           ~0.5x0.5 SLAM feature panel at the world origin, z~0.2
                      (tilted; covered by a conservative AABB)
  ground              plane z = 0

If the world changes, update OBSTACLES here (same rule as the scenario
harness obstacle tables).

Usage as a library (no ROS required):
    from random_goal import GoalSampler, SamplerParams
    s = GoalSampler(SamplerParams())
    x, y, z_agl, margin, worst, attempts = s.sample()   # world frame
    mx, my, mz = GoalSampler.to_map_frame(x, y, z_agl)  # for /nav/goal

Usage standalone:
    python3 random_goal.py -n 5 --seed 42
"""

import argparse
import math
import random
from dataclasses import dataclass

# --- frame constants (see module docstring) --------------------------------
MAP_OFFSET_X = 2.0        # map_x = world_x + MAP_OFFSET_X
MAP_OFFSET_Z = -0.245     # map_z = world_z + MAP_OFFSET_Z (informational;
                          # /nav/goal z is AGL, so no z shift is applied)
GROUND_Z = 0.0            # world-frame ground plane height


@dataclass(frozen=True)
class Cylinder:
    name: str
    cx: float
    cy: float
    radius: float
    z0: float
    z1: float


@dataclass(frozen=True)
class Box:
    """Axis-aligned bounding box (conservative stand-in for tilted objects)."""
    name: str
    cx: float
    cy: float
    cz: float
    hx: float
    hy: float
    hz: float


def _column_field():
    """20x20 columns on a 2 m grid at odd coords -19..19 (ardupilot.sdf)."""
    coords = [-19.0 + 2.0 * i for i in range(20)]
    cols = []
    for i, x in enumerate(coords):
        for j, y in enumerate(coords):
            cols.append(Cylinder('col_%d_%d' % (i, j), x, y, 0.15, 0.0, 10.0))
    return cols


OBSTACLES = tuple(
    _column_field()
    + [
        # nav_test_obstacles (B7), ardupilot.sdf
        Box('S1_wall', 2.0, 0.0, 1.3, 0.15, 2.0, 1.3),
        Box('S2_beam', 3.0, 3.5, 2.45, 0.15, 1.5, 0.15),
        Cylinder('S3_pole', 3.0, -4.0, 0.3, 0.0, 4.0),
        Box('C6_box', 4.5, 0.0, 0.4, 0.4, 0.4, 0.4),
        # cube_grid SLAM panel at the world origin (tilted; conservative AABB)
        Box('cube_grid', 0.0, 0.0, 0.2, 0.30, 0.30, 0.28),
    ]
)


# --- exact point-to-primitive distances (0 when inside) --------------------
def point_cylinder_distance(px, py, pz, c):
    dx, dy = px - c.cx, py - c.cy
    d_rad = math.hypot(dx, dy)
    if d_rad <= c.radius:
        if c.z0 <= pz <= c.z1:
            return 0.0
        return (pz - c.z1) if pz > c.z1 else (c.z0 - pz)
    zq = min(max(pz, c.z0), c.z1)
    return math.hypot(d_rad - c.radius, pz - zq)


def point_box_distance(px, py, pz, b):
    dx = max(abs(px - b.cx) - b.hx, 0.0)
    dy = max(abs(py - b.cy) - b.hy, 0.0)
    dz = max(abs(pz - b.cz) - b.hz, 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def point_in_cylinder(px, py, pz, c):
    return (math.hypot(px - c.cx, py - c.cy) <= c.radius
            and c.z0 <= pz <= c.z1)


def point_in_box(px, py, pz, b):
    return (abs(px - b.cx) <= b.hx and abs(py - b.cy) <= b.hy
            and abs(pz - b.cz) <= b.hz)


def clearance(x, y, z, robot_radius, obstacles=OBSTACLES):
    """Signed clearance of a sphere at (x, y, z): distance to the nearest
    obstacle surface (ground plane included) minus robot_radius.
    Negative => the sphere intersects something. Returns (margin, nearest).
    Assumes z >= 0 (above ground); below-ground points get a negative margin
    via the ground term and are rejected by callers."""
    best = z - GROUND_Z          # ground: height above the plane
    worst = 'ground'
    for o in obstacles:
        if isinstance(o, Cylinder):
            d = point_cylinder_distance(x, y, z, o)
        else:
            d = point_box_distance(x, y, z, o)
        m = d - robot_radius
        if m < best:
            best, worst = m, o.name
    return best, worst


@dataclass
class SamplerParams:
    # sampling region, WORLD frame
    x_min: float = -19.0
    x_max: float = 19.0
    y_min: float = -19.0
    y_max: float = 19.0
    # altitude band, m AGL (== world z, since ground is world z = 0)
    z_min: float = 1.0
    z_max: float = 4.0
    # drone clearance sphere radius (m); 0.45 == the 3-D planner's robot_radius
    robot_radius: float = 0.45
    # reject goals closer than this to the spawn point (world frame)
    min_goal_dist: float = 2.0
    spawn_x: float = -2.0
    spawn_y: float = 0.0
    # rejection-sampling cap per sample() call
    max_attempts: int = 200


class GoalSampler:
    """Rejection sampler: uniform candidate, reject on clearance/region/
    altitude/spawn-distance violations."""

    def __init__(self, params=None, rng=None, obstacles=OBSTACLES):
        self.p = params or SamplerParams()
        self.rng = rng or random.Random()
        self.obstacles = obstacles
        self.last = None   # last accepted goal (world frame), diagnostics only

    def valid(self, x, y, z):
        """(ok, margin, nearest) for a candidate world-frame point."""
        p = self.p
        if not (p.x_min <= x <= p.x_max and p.y_min <= y <= p.y_max):
            return False, -math.inf, 'region'
        if not (p.z_min <= z <= p.z_max):
            return False, -math.inf, 'altitude band'
        if math.hypot(x - p.spawn_x, y - p.spawn_y) < p.min_goal_dist:
            return False, -math.inf, 'too close to spawn'
        margin, worst = clearance(x, y, z, p.robot_radius, self.obstacles)
        return margin >= 0.0, margin, worst

    def sample(self):
        """Sample one goal. Returns (x, y, z_agl, margin, nearest, attempts)
        in the WORLD frame (z_agl == world z == AGL). Raises ValueError when
        max_attempts is exceeded (region/band too tight for the radius)."""
        p = self.p
        for attempt in range(1, p.max_attempts + 1):
            x = self.rng.uniform(p.x_min, p.x_max)
            y = self.rng.uniform(p.y_min, p.y_max)
            z = self.rng.uniform(p.z_min, p.z_max)
            ok, margin, worst = self.valid(x, y, z)
            if ok:
                self.last = (x, y, z)
                return x, y, z, margin, worst, attempt
        raise ValueError(
            'no valid goal in %d attempts -- region/altitude band too tight '
            'for robot_radius %.2f' % (p.max_attempts, p.robot_radius))

    @staticmethod
    def to_map_frame(x_world, y_world, z_agl):
        """World-frame goal -> (x, y, z) for /nav/goal (frame 'map', z = AGL)."""
        return x_world + MAP_OFFSET_X, y_world, z_agl


def _main():
    ap = argparse.ArgumentParser(
        description='Print random collision-free goal poses for the '
                    'ardupilot.sdf world (no ROS required).')
    ap.add_argument('-n', '--count', type=int, default=5,
                    help='number of goals to print (default 5)')
    ap.add_argument('--seed', type=int, default=None,
                    help='RNG seed (default: system entropy)')
    ap.add_argument('--radius', type=float, default=0.45,
                    help='drone clearance sphere radius, m (default 0.45)')
    ap.add_argument('--x-min', type=float, default=-19.0)
    ap.add_argument('--x-max', type=float, default=19.0)
    ap.add_argument('--y-min', type=float, default=-19.0)
    ap.add_argument('--y-max', type=float, default=19.0)
    ap.add_argument('--z-min', type=float, default=1.0, help='m AGL')
    ap.add_argument('--z-max', type=float, default=4.0, help='m AGL')
    args = ap.parse_args()

    params = SamplerParams(
        x_min=args.x_min, x_max=args.x_max,
        y_min=args.y_min, y_max=args.y_max,
        z_min=args.z_min, z_max=args.z_max,
        robot_radius=args.radius)
    rng = random.Random(args.seed) if args.seed is not None else None
    s = GoalSampler(params, rng=rng)

    print('%d random goals (world frame; map = world + (%.1f, 0); z = AGL):'
          % (args.count, MAP_OFFSET_X))
    for i in range(args.count):
        x, y, z, margin, worst, attempts = s.sample()
        mx, my, mz = GoalSampler.to_map_frame(x, y, z)
        print('  %d: world (%7.2f, %7.2f, %4.2f)  map (%7.2f, %7.2f, %4.2f)'
              '  clearance %+.2f m (nearest: %s, %d attempt%s)'
              % (i + 1, x, y, z, mx, my, mz, margin, worst, attempts,
                 '' if attempts == 1 else 's'))


if __name__ == '__main__':
    _main()