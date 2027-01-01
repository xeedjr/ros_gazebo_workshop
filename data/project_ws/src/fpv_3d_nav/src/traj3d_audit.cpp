// Copyright 2026 — Apache-2.0
//
// traj3d_audit — post-hoc collision audit (TRUE_3D_NAVIGATION_PLAN.md
// Phase B task B9). Replays a Trajectory3D against the final OctoMap with
// the planner's sphere collision model and asserts zero occupied
// intersections.
//
// Both inputs are latched (RELIABLE + TRANSIENT_LOCAL): /traj3d/trajectory
// keeps the last planned (and executed) trajectory and /octomap_binary the
// latest map, so the audit can be run any time after a flight without any
// separate logging:
//
//   ros2 run fpv_3d_nav traj3d_audit
//   ros2 run fpv_3d_nav traj3d_audit --ros-args -p robot_radius:=0.45
//
// Exit code: 0 = collision-free, 1 = collisions found, 2 = inputs missing
// or malformed.

#include <rclcpp/rclcpp.hpp>

#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap/ColorOcTree.h>

#include <fpv_3d_nav/msg/trajectory3_d.hpp>

#include "collision_check.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <array>

namespace fpv_3d_nav
{

class Traj3dAudit : public rclcpp::Node
{
public:
  explicit Traj3dAudit(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  int result_code() const {return result_code_;}

private:
  void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg);
  void trajCallback(const fpv_3d_nav::msg::Trajectory3D::SharedPtr msg);
  void timeoutCallback();
  void runAudit();

  // --- parameters ---
  double robot_radius_;
  std::string unknown_policy_;
  double min_occupancy_;
  int min_component_voxels_;
  std::string octomap_topic_;
  std::string traj_topic_;
  double wait_timeout_;

  // --- state ---
  std::shared_ptr<octomap::ColorOcTree> tree_;
  std::shared_ptr<const std::unordered_set<uint64_t>> solid_voxels_;
  fpv_3d_nav::msg::Trajectory3D::SharedPtr traj_;
  bool audited_ = false;
  int result_code_ = 2;  // assume failure until a clean audit proves otherwise
  std::chrono::steady_clock::time_point t_start_;

  // --- I/O ---
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  rclcpp::Subscription<fpv_3d_nav::msg::Trajectory3D>::SharedPtr traj_sub_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
};

Traj3dAudit::Traj3dAudit(const rclcpp::NodeOptions & options)
: Node("traj3d_audit", options),
  t_start_(std::chrono::steady_clock::now())
{
  robot_radius_ = declare_parameter("robot_radius", 0.45);
  unknown_policy_ = declare_parameter("unknown_policy", std::string("free"));
  // Must match path_planner_3d's min_occupancy (identical collision model).
  min_occupancy_ = declare_parameter("min_occupancy", 0.8);
  // Must match path_planner_3d's min_component_voxels (identical collision
  // model): occupied cells in smaller connected clusters are noise, not
  // obstacles (the /octomap_binary wire format carries no graded prob).
  min_component_voxels_ = declare_parameter("min_component_voxels", 64);
  octomap_topic_ = declare_parameter("octomap_topic", std::string("/octomap_binary"));
  traj_topic_ = declare_parameter("traj_topic", std::string("/traj3d/trajectory"));
  wait_timeout_ = declare_parameter("wait_timeout", 30.0);

  // Match the publishers' QoS (RELIABLE + TRANSIENT_LOCAL) so the latched
  // trajectory + map are delivered even though this node starts late.
  rclcpp::QoS latch_qos(1);
  latch_qos.reliable();
  latch_qos.transient_local();
  octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
    octomap_topic_, latch_qos,
    std::bind(&Traj3dAudit::octomapCallback, this, std::placeholders::_1));
  traj_sub_ = create_subscription<fpv_3d_nav::msg::Trajectory3D>(
    traj_topic_, latch_qos,
    std::bind(&Traj3dAudit::trajCallback, this, std::placeholders::_1));

  timeout_timer_ = create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&Traj3dAudit::timeoutCallback, this));

  RCLCPP_INFO(
    get_logger(),
    "traj3d_audit: waiting for latched %s + %s (robot_radius=%.2f m, policy=%s, min_occupancy=%.2f, min_component_voxels=%d, timeout=%.0f s)",
    traj_topic_.c_str(), octomap_topic_.c_str(), robot_radius_,
    unknown_policy_.c_str(), min_occupancy_, min_component_voxels_, wait_timeout_);
}

void Traj3dAudit::octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg)
{
  if (audited_) {
    return;
  }
  octomap::AbstractOcTree * tree = octomap_msgs::msgToMap(*msg);
  if (tree == nullptr) {
    RCLCPP_WARN(get_logger(), "failed to deserialize %s", octomap_topic_.c_str());
    return;
  }
  auto * color_tree = dynamic_cast<octomap::ColorOcTree *>(tree);
  if (color_tree == nullptr) {
    RCLCPP_ERROR(get_logger(), "octomap message is not a ColorOcTree");
    delete tree;
    return;
  }
  tree_ = std::shared_ptr<octomap::ColorOcTree>(color_tree);
  solid_voxels_ = std::make_shared<const std::unordered_set<uint64_t>>(
    buildSolidVoxels(tree_, min_component_voxels_));
  RCLCPP_INFO(get_logger(), "octomap received (resolution %.3f m)", tree_->getResolution());
  runAudit();
}

void Traj3dAudit::trajCallback(const fpv_3d_nav::msg::Trajectory3D::SharedPtr msg)
{
  if (audited_) {
    return;
  }
  traj_ = msg;
  RCLCPP_INFO(
    get_logger(), "trajectory received (planner=%s, %lu samples)",
    msg->planner.c_str(), static_cast<unsigned long>(msg->time_sec.size()));
  runAudit();
}

void Traj3dAudit::timeoutCallback()
{
  if (audited_) {
    return;
  }
  const auto elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - t_start_).count();
  if (elapsed > wait_timeout_) {
    audited_ = true;
    result_code_ = 2;
    RCLCPP_ERROR(
      get_logger(),
      "timeout (%.0f s) waiting for inputs: octomap=%s trajectory=%s -- aborting",
      wait_timeout_, tree_ ? "got" : "MISSING", traj_ ? "got" : "MISSING");
    rclcpp::shutdown();
  }
}

void Traj3dAudit::runAudit()
{
  if (audited_ || !tree_ || !traj_) {
    return;
  }
  audited_ = true;

  const auto & t = *traj_;
  const size_t n = t.time_sec.size();
  if (n == 0 || t.x.size() != n || t.y.size() != n || t.z.size() != n) {
    result_code_ = 2;
    RCLCPP_ERROR(
      get_logger(), "malformed trajectory (n_t=%lu n_x=%lu n_y=%lu n_z=%lu)",
      static_cast<unsigned long>(n), static_cast<unsigned long>(t.x.size()),
      static_cast<unsigned long>(t.y.size()), static_cast<unsigned long>(t.z.size()));
    rclcpp::shutdown();
    return;
  }

  size_t collisions = 0;
  size_t first_i = 0;
  std::vector<std::array<double, 3>> coll_pts;  // up to 40, for diagnosis
  for (size_t i = 0; i < n; ++i) {
    if (!sphereFree(tree_, t.x[i], t.y[i], t.z[i], robot_radius_, unknown_policy_, min_occupancy_,
                    solid_voxels_ ? solid_voxels_.get() : nullptr)) {
      if (collisions == 0) {
        first_i = i;
      }
      if (coll_pts.size() < 40) {
        coll_pts.push_back({t.x[i], t.y[i], t.z[i]});
      }
      ++collisions;
    }
  }

  if (collisions == 0) {
    result_code_ = 0;
    RCLCPP_INFO(
      get_logger(),
      "AUDIT PASS: %lu/%lu samples collision-free (robot_radius=%.2f m, policy=%s, "
      "planner=%s, duration=%.1f s)",
      static_cast<unsigned long>(n), static_cast<unsigned long>(n), robot_radius_,
      unknown_policy_.c_str(), t.planner.c_str(), t.time_sec.back());
  } else {
    result_code_ = 1;
    RCLCPP_ERROR(
      get_logger(),
      "AUDIT FAIL: %lu/%lu samples collide (first at t=%.2f s: %.2f %.2f %.2f; "
      "robot_radius=%.2f m, policy=%s, planner=%s)",
      static_cast<unsigned long>(collisions), static_cast<unsigned long>(n),
      t.time_sec[first_i], t.x[first_i], t.y[first_i], t.z[first_i],
      robot_radius_, unknown_policy_.c_str(), t.planner.c_str());
    for (size_t k = 0; k < coll_pts.size(); ++k) {
      RCLCPP_ERROR(get_logger(), "  coll[%02zu] (%.2f, %.2f, %.2f)", k,
                   coll_pts[k][0], coll_pts[k][1], coll_pts[k][2]);
    }
  }
  rclcpp::shutdown();
}

}  // namespace fpv_3d_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fpv_3d_nav::Traj3dAudit>();
  rclcpp::spin(node);
  const int code = node->result_code();
  rclcpp::shutdown();
  return code;
}
