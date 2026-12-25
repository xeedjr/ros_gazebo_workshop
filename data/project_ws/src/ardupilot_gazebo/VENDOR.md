# Vendored: ardupilot_gazebo

This directory is a **vendored copy** of the ArduPilot Gazebo (gz-sim) plugin
package, pinned for reproducible builds of the ArduPilot SITL FPV stack.

- **Upstream**: https://github.com/ArduPilot/ardupilot_gazebo
- **Vendored commit**: `f116b03552d05c8d0b0bed5ed67033a1183121d1`
- **Gazebo version**: Harmonic (gz-sim8) — matches `ENV GZ_VERSION harmonic`
  in the Dockerfile and the `package.xml` `<depend condition="$GZ_VERSION ==
  harmonic">` entries.
- The upstream `.git` directory was **stripped** so this tree is tracked
  directly in the workspace repo. Do not `git init` here.

## Why vendored

1. **Pin**: the SITL/JSON-FDM integration is sensitive to the plugin version;
   vendoring freezes it against upstream churn.
2. **Local patch** (below) that is not upstream.

## Local changes

### `src/ArduPilotPlugin.cc` — Phase 2 external-position injection

Adds an optional input that lets an external position estimate (RTAB-Map SLAM)
replace the physics position in the JSON state sent to ArduPilot SITL, so the
SLAM estimate acts as the vehicle's "GPS". Attitude is unaffected (still from
the IMU/physics). This is the only source file modified from upstream.

- New SDF parameters on the `<plugin>` block:
  - `use_external_position` (bool, default `false`)
  - `external_position_topic` (string, default `/external_position`)
- New `gz::sim::systems::ArduPilotPluginPrivate` members: `useExternalPosition`,
  `externalPositionTopic`, `externalPosition`, `externalPositionValid`,
  `externalPositionOffset`, `externalPositionOffsetLatched`,
  `externalPositionMutex`, and callback `ExternalPositionCb(const
  gz::msgs::Pose&)`.
- `Configure` reads the two parameters and, when enabled, subscribes to the
  topic via the existing `gz::transport::Node`.
- `CreateStateJSON` gates the `"position"` array write: when enabled and a
  position has been received, the external position is written instead of
  `wldAToBdyA.Pos()`. Both are in the Aircraft world frame (NED), home-relative
  — the same frame SITL's JSON `position` field expects.
- **Offset latch** (added 2026-12-25): the external stream is anchored to the
  RTAB-Map map origin, not to the SITL home, and the drone does not spawn at
  the home, so reporting the raw external pose would make the GPS jump by the
  map-origin offset the first time a pose arrives. The first received pose
  therefore latches `externalPositionOffset = physicsPos - externalPos` (once,
  under the mutex) and every subsequent external pose is reported shifted by
  it: the external stream's *dynamics* drive SITL, the physics position only
  seeds the frame offset. The transition physics -> external is seamless, and
  the producer's `origin_ned` convention stops mattering.
- Added `#include <gz/msgs/pose.pb.h>`.

The feature is **off by default**; the FPV stack enables it by passing
`use_external_position:=true` to `models/iris_fpv/model.urdf.xacro` (launch arg
`rtabmap_gps:=true`). The position producer is
`fpv_ardupilot/rtabmap_gps_node` (home-relative NED from the RTAB-Map TF).

Verified: the patched package compiles (colcon, all four plugins link) and the
resulting `libArduPilotPlugin.so` contains the new symbols/strings.

## Notes

- The upstream `models/` and `worlds/` are kept as-is for reference, but the FPV
  stack does **not** use them. It uses:
  - model `ros_gz_example_description/models/iris_fpv` (iris geometry + t265
    stereo + IMU + the ArduPilotPlugin config), and
  - world `ros_gz_example_gazebo/worlds/ardupilot.sdf` (Adelaide spherical
    origin == SITL home).
- The vendored `hooks/ardupilot_gazebo.sh.in` sets `GZ_SIM_PLUGIN_PATH`, but
  **gz-sim8 does not read that variable** (it searches `GZ_SIM_SYSTEM_PLUGIN_PATH`,
  plus `~/.gz/sim/plugins` and the install dir). `ros_gz_example_bringup/
  launch/ardupilot.launch.py` therefore sets `GZ_SIM_SYSTEM_PLUGIN_PATH`
  explicitly. The hooks are left untouched.
- To update: re-clone upstream at the desired commit, re-apply the
  `ArduPilotPlugin.cc` patch above, and re-strip `.git`.