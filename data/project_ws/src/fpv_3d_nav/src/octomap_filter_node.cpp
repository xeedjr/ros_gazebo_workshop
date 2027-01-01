// Copyright 2027 — Apache-2.0
//
// octomap_filter_node -- republishes RTAB-Map's live OctoMap with small
// occupied clusters (stereo-noise blobs) removed.
//
// Motivation: /octomap_binary's wire format is BINARY per node (see
// collision_check.hpp), so a probability threshold cannot separate stereo
// noise from real obstacles. The filter therefore uses the SAME solid-cluster
// criterion as path_planner_3d's collision check: occupied voxels whose
// 26-connected component has >= min_component_voxels voxels are kept
// ("solid"); smaller clusters are marked free. Keep min_component_voxels
// identical to config/path_planner_3d.yaml so the displayed map matches what
// the planner actually avoids.
//
// The filtered tree is published on /octomap_filtered_binary with the same
// QoS as the input (RELIABLE + TRANSIENT_LOCAL) and is consumed by the
// fpv.rviz Octomap displays. path_planner_3d keeps subscribing to the RAW
// map and applies the same filter internally -- this node exists so the
// DISPLAYED map (and other consumers) are denoised.
//
// Noise leaves are not deleted from the tree (octomap has no leaf-erase API
// that keeps the structure intact); their log-odds are set to the tree's
// minimum clamp, which makes isNodeOccupied() false -- enough for RViz
// rendering and any occupancy-based consumer.

#include <rclcpp/rclcpp.hpp>

#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap/ColorOcTree.h>

#include "collision_check.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace fpv_3d_nav
{

class OctomapFilterNode : public rclcpp::Node
{
public:
  explicit OctomapFilterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("octomap_filter_node", options)
  {
    input_topic_ = declare_parameter("octomap_topic", std::string("/octomap_binary"));
    output_topic_ = declare_parameter("filtered_topic", std::string("/octomap_filtered_binary"));
    // KEEP IDENTICAL to path_planner_3d.min_component_voxels (same criterion).
    min_component_voxels_ = declare_parameter("min_component_voxels", 64);

    // Match the RTAB-Map octomap publisher QoS (RELIABLE + TRANSIENT_LOCAL)
    // so the latched filtered map is available to late subscribers (RViz).
    rclcpp::QoS qos(1);
    qos.reliable();
    qos.transient_local();
    sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      input_topic_, qos,
      std::bind(&OctomapFilterNode::onOctomap, this, std::placeholders::_1));
    pub_ = create_publisher<octomap_msgs::msg::Octomap>(output_topic_, qos);

    RCLCPP_INFO(
      get_logger(),
      "octomap_filter_node up: %s -> %s (min_component_voxels=%d)",
      input_topic_.c_str(), output_topic_.c_str(), min_component_voxels_);
  }

private:
  void onOctomap(const octomap_msgs::msg::Octomap::SharedPtr msg);

  std::string input_topic_, output_topic_;
  int min_component_voxels_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr sub_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr pub_;
};

void OctomapFilterNode::onOctomap(const octomap_msgs::msg::Octomap::SharedPtr msg)
{
  octomap::AbstractOcTree * tree = octomap_msgs::msgToMap(*msg);
  if (tree == nullptr) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "failed to deserialize %s message",
      input_topic_.c_str());
    return;
  }
  octomap::ColorOcTree * color_tree = dynamic_cast<octomap::ColorOcTree *>(tree);
  if (color_tree == nullptr) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "input is not a ColorOcTree; nothing to filter");
    delete tree;
    return;
  }
  auto filtered = std::shared_ptr<octomap::ColorOcTree>(color_tree);

  // Solid-cluster criterion shared with path_planner_3d.
  auto solid = buildSolidVoxels(filtered, min_component_voxels_);

  // Mark occupied leaves that belong to NO component >= min_component_voxels
  // as free. Keys are collected first (the tree must not mutate during leaf
  // iteration). A possibly-pruned leaf is kept when ANY of the voxels it
  // covers belongs to a large-enough component (a leaf cannot be split).
  const double res = filtered->getResolution();
  const float free_log_odds = filtered->getClampingThresMin();
  std::vector<octomap::OcTreeKey> noise_keys;
  size_t occupied_leaves = 0;
  for (auto it = filtered->begin_leafs(), end = filtered->end_leafs(); it != end; ++it) {
    octomap::ColorOcTreeNode & node = *it;
    if (!filtered->isNodeOccupied(&node)) {
      continue;
    }
    ++occupied_leaves;
    // Covered voxel span of this (possibly pruned) leaf -- same expansion as
    // buildSolidVoxels.
    const unsigned depth = it.getDepth();
    const octomap::point3d c = filtered->keyToCoord(it.getKey(), depth);
    const int n = std::max(1, (int)std::lround(filtered->getNodeSize(depth) / res));
    const int cx = (int)std::floor(c.x() / res);
    const int cy = (int)std::floor(c.y() / res);
    const int cz = (int)std::floor(c.z() / res);
    const int lo = -(n / 2);
    bool any_solid = false;
    for (int dx = lo; dx < n + lo && !any_solid; ++dx) {
      for (int dy = lo; dy < n + lo && !any_solid; ++dy) {
        for (int dz = lo; dz < n + lo; ++dz) {
          if (solid.count(packVoxel(cx + dx, cy + dy, cz + dz))) {
            any_solid = true;
            break;
          }
        }
      }
    }
    if (!any_solid) {
      noise_keys.push_back(it.getKey());
    }
  }

  for (const auto & key : noise_keys) {
    filtered->setNodeValue(key, free_log_odds);
  }

  octomap_msgs::msg::Octomap out;
  out.header.frame_id = msg->header.frame_id;
  out.header.stamp = this->now();
  if (!octomap_msgs::binaryMapToMsg(*filtered, out)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "failed to serialize the filtered tree");
    return;
  }
  pub_->publish(out);

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 10000,
    "octomap filter: %zu occupied leaves, %zu solid voxels kept, %zu noise "
    "leaves cleared", occupied_leaves, solid.size(), noise_keys.size());
}

}  // namespace fpv_3d_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fpv_3d_nav::OctomapFilterNode>());
  rclcpp::shutdown();
  return 0;
}