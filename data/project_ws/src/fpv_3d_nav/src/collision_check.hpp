// Copyright 2026 — Apache-2.0
//
// Shared sphere-vs-octree collision check, used by path_planner_3d (state
// validity + post-plan re-check) and traj3d_audit (post-hoc audit) so both
// apply the IDENTICAL collision model (TRUE_3D_NAVIGATION_PLAN.md B3/B9).
//
// Sphere model: center + 26 direction surface samples (6 axis-aligned faces
// + 12 edge midpoints + 8 cube corners, each normalized to unit length).
// A sample landing in unmapped space is treated per `policy`: "free"/
// "margin" allow it, "blocked" rejects.
//
// NOTE: this is a discrete approximation of a solid sphere -- a thin
// obstacle can still slip between two sample directions. The planner
// compensates for the residual gap (and for segment interiors dipping
// below the clearance radius between validated states) by validating with
// a bulge-inflated radius -- see path_planner_3d.cpp "segment-bulge
// correction". A fully exact check would need an octree descent; the 26-
// direction model shrinks the worst-case angular gap from ~55 deg to ~35 deg.

#ifndef FPV_3D_NAV_COLLISION_CHECK_HPP_
#define FPV_3D_NAV_COLLISION_CHECK_HPP_

#include <octomap/ColorOcTree.h>

#include <memory>
#include <string>

namespace fpv_3d_nav
{

inline bool sphereFree(
  const std::shared_ptr<octomap::ColorOcTree> & tree,
  double x, double y, double z, double radius, const std::string & policy)
{
  if (!tree) {
    return policy != "blocked";
  }
  auto point_free = [&](double px, double py, double pz) -> bool {
    octomap::OcTreeNode * node = tree->search(px, py, pz);
    if (node == nullptr) {
      // Unmapped / unknown space.
      return policy == "free" || policy == "margin";
    }
    return !tree->isNodeOccupied(node);
  };
  if (!point_free(x, y, z)) {
    return false;
  }
  static const double kE = 0.7071;   // 1/sqrt(2) -- edge midpoints
  static const double kC = 0.5774;   // 1/sqrt(3) -- cube corners
  static const double dirs[26][3] = {
    // 6 axis-aligned faces
    {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    // 12 edge midpoints
    {kE, kE, 0}, {-kE, kE, 0}, {kE, -kE, 0}, {-kE, -kE, 0},
    {kE, 0, kE}, {-kE, 0, kE}, {kE, 0, -kE}, {-kE, 0, -kE},
    {0, kE, kE}, {0, -kE, kE}, {0, kE, -kE}, {0, -kE, -kE},
    // 8 cube corners
    {kC, kC, kC}, {-kC, kC, kC}, {kC, -kC, kC}, {-kC, -kC, kC},
    {kC, kC, -kC}, {-kC, kC, -kC}, {kC, -kC, -kC}, {-kC, -kC, -kC},
  };
  for (const auto & d : dirs) {
    if (!point_free(x + d[0] * radius, y + d[1] * radius, z + d[2] * radius)) {
      return false;
    }
  }
  return true;
}

}  // namespace fpv_3d_nav

#endif  // FPV_3D_NAV_COLLISION_CHECK_HPP_
