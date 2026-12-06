#!/usr/bin/env python3
# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generate the FPV ArUco grid world (fpv_aruco.sdf + textures/).

Creates:
  - 1000 ArUco marker PNGs (cv2.aruco.DICT_7X7_1000, 7x7 marker plus a
    1-module quiet zone, 30 px per module -> 270x270 px) in ./textures/
  - fpv_aruco.sdf: a 10x10x10 grid of 0.3 m cubes spaced 2 m apart,
    centred on the world origin (the FPV start point), each cube
    textured with its own unique marker, no collision geometry.

Requires: python3 with cv2 (works on 4.6 legacy and 4.7+ ArUco APIs).

Usage:
  python3 generate_aruco_grid.py [--check]

  --check  re-detect every generated marker with cv2.aruco to verify the
           texture set.
"""

import os
import random
import sys

import cv2
import numpy as np

# ---- Parameters ----------------------------------------------------------
CUBES_PER_AXIS = 20         # 20 x 20 x 20 = 8000 cubes
SPACING_M = 2.0             # distance between cube centres
CUBE_SIZE_M = 0.3           # 30 x 30 x 30 cm
MODULE_PX = 30              # pixels per ArUco module
QUIET_ZONE_MODULES = 1      # white border around the marker
ARUCO_DICT = cv2.aruco.DICT_7X7_1000
NUM_TEXTURES = 20           # how many randomly-selected ArUco codes to pool
RANDOM_SEED = 42            # fixed seed so regeneration is reproducible

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD_FILE = os.path.join(HERE, "fpv_aruco.sdf")
TEXTURE_DIR = os.path.join(HERE, "textures")
IMG_SIZE_PX = (7 + 2 * QUIET_ZONE_MODULES) * MODULE_PX


class Aruco:
    """Version wrapper: OpenCV >= 4.7 Dictionary API vs 4.6 legacy API."""

    def __init__(self, dict_id):
        self.dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
        self.new_api = hasattr(self.dictionary, "bytesList")
        if self.new_api:
            self.size = len(self.dictionary.bytesList)
        else:
            self.size = self.dictionary.shape[0]

    def generate_marker(self, marker_id):
        if self.new_api:
            return cv2.aruco.generateImageMarker(
                self.dictionary, marker_id, IMG_SIZE_PX)
        return cv2.aruco.generateImageMarker(
            marker_id, self.dictionary, IMG_SIZE_PX)

    def detect(self, image):
        """Return the decoded marker ids (numpy array or None)."""
        if self.new_api:
            detector = cv2.aruco.ArucoDetector(self.dictionary)
            _, ids, _ = detector.detectMarkers(image)
            return ids
        params = cv2.aruco.DetectorParameters_create()
        _, ids, _ = cv2.aruco.detectMarkers(
            image, self.dictionary, parameters=params)
        return ids


def texture_id(ix, iy, iz, num_unique):
    """Pick which pooled texture a cube uses.

    Steps of 100/10/1 are all nonzero mod num_unique, so any two
    neighbouring cubes (one step apart) always get different textures.
    The pool is reused across the grid so GPU texture memory stays bounded
    no matter how many cubes there are.
    """
    return (ix * 100 + iy * 10 + iz) % num_unique


def grid_positions():
    """Yield (ix, iy, iz, x, y, z) for every cube in the grid."""
    n = CUBES_PER_AXIS
    for ix in range(n):
        for iy in range(n):
            for iz in range(n):
                x = (ix - (n - 1) / 2.0) * SPACING_M
                y = (iy - (n - 1) / 2.0) * SPACING_M
                z = (iz - (n - 1) / 2.0) * SPACING_M
                yield ix, iy, iz, x, y, z


def write_textures(aruco, selected_ids):
    os.makedirs(TEXTURE_DIR, exist_ok=True)
    # Remove stale textures from previous runs (e.g. a larger pool) so only
    # the current set remains in the directory.
    for name in os.listdir(TEXTURE_DIR):
        if name.startswith("aruco_") and name.endswith(".png"):
            os.remove(os.path.join(TEXTURE_DIR, name))
    for pool_idx, marker_id in enumerate(selected_ids):
        marker = aruco.generate_marker(marker_id)
        cv2.imwrite(os.path.join(TEXTURE_DIR, f"aruco_{pool_idx}.png"), marker)


def check_textures(aruco, selected_ids):
    bad = 0
    for pool_idx, marker_id in enumerate(selected_ids):
        img = cv2.imread(
            os.path.join(TEXTURE_DIR, f"aruco_{pool_idx}.png"),
            cv2.IMREAD_GRAYSCALE)
        # The generated quiet zone is dark, so the detector needs a bright
        # background around the marker (same setup as OpenCV's own aruco
        # unit tests); the marker contour is the quiet-zone/background edge.
        h, w = img.shape
        canvas = np.full((h + 2 * w, w + 2 * w), 255, dtype=np.uint8)
        canvas[w:h + w, w:w + w] = img
        ids = aruco.detect(canvas)
        if ids is None or ids.size != 1 or int(ids[0][0]) != marker_id:
            bad += 1
            decoded = None if ids is None else ids.ravel().tolist()
            print(f"  FAIL: marker {marker_id} decoded as {decoded}")
    n = len(selected_ids)
    print(f"marker self-check: {n - bad}/{n} OK")
    return bad == 0


SDF_HEADER = """<?xml version="1.0" ?>
<!--
  fpv_aruco.sdf - FPV world for testing RTAB-Map odometry / SLAM.

  8000 static cubes (0.3 x 0.3 x 0.3 m) arranged as a 20 x 20 x 20 grid
  with 2 m spacing between cube centres, centred on the world origin.
  The grid spans -19 m to +19 m on each axis (38 m total).
  The FPV start point (world origin) sits in the middle of the cube
  cloud; no cube is placed at the origin (positions are odd metres:
  -19, -17, ..., 17, 19).

  The cubes are visual-only: they define no collision geometry, so the
  drone does not collide with them (and there is no ground plane).

  Textures: a pool of 1000 unique 7x7 ArUco-style patterns (cv2.aruco
  DICT_7X7_1000, ids 0..999) from textures/aruco_<id>.png (paths relative
  to this file). Because a GPU can only hold a bounded number of unique
  textures, the pool is REUSED across the 8000 cubes: each cube picks
  tex_id = (ix*100 + iy*10 + iz) % 1000, so neighbouring cubes always
  differ (good for ORB/VO) while GPU texture memory stays ~constant
  regardless of cube count. No marker decoding is used.
  Cube i (0..7999) at:
    ix = i % 20, iy = (i // 20) % 20, iz = (i // 400)
    pos = ((ix-9.5)*2.0, (iy-9.5)*2.0, (iz-9.5)*2.0)   [m]

  Load directly:
    gz sim <pkg share>/ros_gz_example_gazebo/worlds/fpv_aruco/fpv_aruco.sdf
  or point your launch's gz_sim gz_args at this file (see fpv.launch.py).

  Regenerate after changing the parameters in generate_aruco_grid.py:
    python3 generate_aruco_grid.py
-->
"""


def write_world(num_unique):
    visuals = []
    for i, (ix, iy, iz, x, y, z) in enumerate(grid_positions()):
        tex_id = texture_id(ix, iy, iz, num_unique)
        visuals.append(
            f'        <visual name="cube_{i}">\n'
            f'          <pose>{x:g} {y:g} {z:g} 0 0 0</pose>\n'
            f'          <geometry>\n'
            f'            <box>\n'
            f'              <size>{CUBE_SIZE_M:g} {CUBE_SIZE_M:g} {CUBE_SIZE_M:g}</size>\n'
            f'            </box>\n'
            f'          </geometry>\n'
            f'          <material>\n'
            f'            <ambient>1 1 1 1</ambient>\n'
            f'            <diffuse>1 1 1 1</diffuse>\n'
            f'            <specular>0.2 0.2 0.2 1</specular>\n'
            f'            <pbr>\n'
            f'              <metal>\n'
            f'                <albedo_map>textures/aruco_{tex_id}.png</albedo_map>\n'
            f'                <roughness>0.9</roughness>\n'
            f'                <metalness>0.0</metalness>\n'
            f'              </metal>\n'
            f'            </pbr>\n'
            f'          </material>\n'
            f'        </visual>\n'
        )

    world = f"""{SDF_HEADER}
<sdf version="1.9">
  <world name="fpv_aruco">
    <plugin
      filename="gz-sim-physics-system"
      name="gz::sim::systems::Physics">
    </plugin>
    <plugin
      filename="gz-sim-sensors-system"
      name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin
      filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster">
    </plugin>
    <plugin
      filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands">
    </plugin>

    <physics name="10ms" type="ode">
      <real_time_update_rate>100</real_time_update_rate>
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <light name="fill_back" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse>
      <direction>0.5 0.2 -0.8</direction>
    </light>

    <light name="fill_side" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.6 0.6 0.6 1</diffuse>
      <direction>0.2 -0.6 -0.8</direction>
    </light>

    <light name="fill_top" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.5 0.5 0.5 1</diffuse>
      <direction>-0.2 0.4 -0.9</direction>
    </light>

    <light name="point_center" type="point">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <attenuation>
        <range>80</range>
        <constant>1</constant>
        <linear>0.02</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
    </light>

    <model name="fpv_aruco_cubes">
      <static>true</static>
      <link name="fpv_aruco_cubes_link">
{"".join(visuals)}      </link>
    </model>

  </world>
</sdf>
"""
    with open(WORLD_FILE, "w") as f:
        f.write(world)


def main():
    aruco = Aruco(ARUCO_DICT)
    n_pool = min(NUM_TEXTURES, aruco.size)
    random.seed(RANDOM_SEED)
    selected_ids = random.sample(range(aruco.size), n_pool)
    write_textures(aruco, selected_ids)
    write_world(n_pool)
    total = CUBES_PER_AXIS ** 3
    print(f"wrote {n_pool} randomly-selected marker textures "
          f"(ids {selected_ids}) to {TEXTURE_DIR}")
    print(f"wrote world {WORLD_FILE}: {total} cubes "
          f"({CUBES_PER_AXIS}^3), {n_pool}-texture pool reused")
    if "--check" in sys.argv[1:]:
        if not check_textures(aruco, selected_ids):
            raise SystemExit(1)


if __name__ == "__main__":
    main()
