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
// Noise filtering (2027-01-01 finding): the /octomap_binary wire format is
// BINARY per node -- octomap's readBinaryNode/writeBinaryNode encode each
// child in 2 bits (free/occupied/unknown) and assign the READER tree's
// clamping_thres_max to every occupied leaf. Graded log-odds probabilities
// therefore never reach any subscriber: every occupied cell arrives as
// ~0.971 (the reader's default clamp) regardless of RTAB-Map's GridGlobal
// sensor model. A probability threshold cannot separate stereo-noise specks
// from real obstacles over this topic. Instead, callers pass a "solid voxel"
// set (buildSolidVoxels): occupied cells belonging to connected components
// (26-neighborhood at tree resolution) smaller than `min_component_voxels`
// are treated as noise and do not block; real obstacles (columns, panels,
// ground -- >=180 voxels at 5 cm in this world; observed noise clusters
// <=15) still block.
//
// Occupancy threshold: a mapped cell only blocks when its occupancy
// probability >= `min_occupancy` (default 0.5, matching the tree's built-in
// isNodeOccupied threshold). Kept as a secondary knob; over the binary wire
// every occupied cell is ~0.971, so the solid-cluster filter above is what
// actually rejects noise.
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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace fpv_3d_nav
{

// Pack a voxel index into a 64-bit key: 21 bits per axis, two's-complement
// (bijective for |coord| < 2^20 voxels -- ~52 km at 5 cm resolution).
inline uint64_t packVoxel(int x, int y, int z)
{
  return ((uint64_t)((uint32_t)x & 0x1FFFFFu)) |
         ((uint64_t)((uint32_t)y & 0x1FFFFFu) << 21) |
         ((uint64_t)((uint32_t)z & 0x1FFFFFu) << 42);
}

inline int unpackAxis(uint64_t v)
{
  uint32_t u = (uint32_t)(v & 0x1FFFFFu);
  if (u & 0x100000u) {
    u |= 0xFFE00000u;  // sign-extend from bit 20
  }
  return (int)u;
}

inline void unpackVoxel(uint64_t key, int & x, int & y, int & z)
{
  x = unpackAxis(key);
  y = unpackAxis(key >> 21);
  z = unpackAxis(key >> 42);
}

// Build the set of voxel keys belonging to connected components (26-
// neighborhood) of occupied cells with at least `min_voxels` cells. Cells
// outside the set are noise specks and must not block (see header notes).
// Recompute whenever the tree is replaced; cost is O(occupied voxels).
inline std::unordered_set<uint64_t> buildSolidVoxels(
  const std::shared_ptr<octomap::ColorOcTree> & tree, int min_voxels)
{
  std::unordered_set<uint64_t> solid;
  if (!tree || min_voxels <= 1) {
    return solid;
  }
  const double res = tree->getResolution();

  // 1) occupied leaf voxels; pruned leaves cover >1 voxel at this resolution.
  std::unordered_set<uint64_t> occ;
  occ.reserve(tree->size() * 2);
  for (auto it = tree->begin_leafs(), end = tree->end_leafs(); it != end; ++it) {
    octomap::ColorOcTreeNode & node = *it;
    if (!tree->isNodeOccupied(&node)) {
      continue;
    }
    const unsigned depth = it.getDepth();
    const octomap::point3d c = tree->keyToCoord(it.getKey(), depth);
    const int n = std::max(1, (int)std::lround(tree->getNodeSize(depth) / res));
    const int cx = (int)std::floor(c.x() / res);
    const int cy = (int)std::floor(c.y() / res);
    const int cz = (int)std::floor(c.z() / res);
    const int lo = -(n / 2);
    for (int dx = lo; dx < n + lo; ++dx)
      for (int dy = lo; dy < n + lo; ++dy)
        for (int dz = lo; dz < n + lo; ++dz)
          occ.insert(packVoxel(cx + dx, cy + dy, cz + dz));
  }

  // 2) flood-fill 26-connected components; keep components with >= min_voxels.
  std::unordered_map<uint64_t, int> comp;
  comp.reserve(occ.size() * 2);
  std::vector<int> comp_size;
  std::queue<uint64_t> q;
  for (uint64_t start : occ) {
    if (comp.count(start)) {
      continue;
    }
    const int id = (int)comp_size.size();
    q.push(start);
    comp[start] = id;
    int cnt = 0;
    while (!q.empty()) {
      const uint64_t cur = q.front();
      q.pop();
      ++cnt;
      int x, y, z;
      unpackVoxel(cur, x, y, z);
      for (int a = -1; a <= 1; ++a)
        for (int b = -1; b <= 1; ++b)
          for (int c2 = -1; c2 <= 1; ++c2) {
            const uint64_t nb = packVoxel(x + a, y + b, z + c2);
            if (occ.count(nb) && !comp.count(nb)) {
              comp[nb] = id;
              q.push(nb);
            }
          }
    }
    comp_size.push_back(cnt);
  }
  for (const auto & kv : comp) {
    if (comp_size[kv.second] >= min_voxels) {
      solid.insert(kv.first);
    }
  }
  return solid;
}

inline bool sphereFree(
  const std::shared_ptr<octomap::ColorOcTree> & tree,
  double x, double y, double z, double radius, const std::string & policy,
  double min_occupancy = 0.5,
  const std::unordered_set<uint64_t> * solid_voxels = nullptr)
{
  if (!tree) {
    return policy != "blocked";
  }
  const double res = tree->getResolution();
  auto point_free = [&](double px, double py, double pz) -> bool {
    octomap::OcTreeNode * node = tree->search(px, py, pz);
    if (node == nullptr) {
      // Unmapped / unknown space.
      return policy == "free" || policy == "margin";
    }
    // Mapped space: blocks only at/above the occupancy threshold.
    // (tree->isNodeOccupied(node) would hard-code the tree's 0.5 threshold.)
    if (node->getOccupancy() < min_occupancy) {
      return true;
    }
    // Occupied: with a solid-voxel set, only cells belonging to a large
    // enough connected cluster block; isolated stereo-noise specks are free.
    // Without a set, fall back to the legacy behavior (all occupied blocks).
    if (solid_voxels != nullptr) {
      const uint64_t vk = packVoxel(
        (int)std::floor(px / res), (int)std::floor(py / res), (int)std::floor(pz / res));
      return solid_voxels->count(vk) == 0;
    }
    return false;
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