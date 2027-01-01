// Copyright 2026 — Apache-2.0
//
// path_planner_3d — OMPL-based 3-D collision-free planner over RTAB-Map's live
// OctoMap. Implements TRUE_3D_NAVIGATION_PLAN.md Phase B (B2-B5):
//   - Octree ingestion of /octomap_binary (RELIABLE + TRANSIENT_LOCAL), kept as
//     a map-frame ColorOcTree snapshot (B2).
//   - ompl::base::RealVectorStateSpace(3) + a custom sphere StateValidityChecker
//     (center + 14 direction surface samples) with an unknown-space policy
//     (B3).
//   - ompl::geometric::InformedRRTstar (default; RRTstar selectable) over an
//     AABB taken from the octree extents + margin (B3).
//   - PathSimplifier vertex reduction + segment validation with a
//     raw-path fallback + trapezoidal
//     time-parameterization with fixed-dt resampling + a post-hoc collision
//     re-check (B4).
//   - PlanPath action server; publishes the resulting Trajectory3D on
//     /traj3d/trajectory for the mavlink_cmd_node LOCAL_NED position executor
//     (B5).
//
// The start state is the robot's current map-frame position from TF
// (map -> base_link). The goal is the action goal (map frame). v1 plans to the
// exact goal point; goal-region (tolerance-box) sampling and B-spline smoothing
// are noted follow-ups.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap/ColorOcTree.h>
#include <octomap/octomap.h>

#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "collision_check.hpp"

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/geometric/planners/rrt/InformedRRTstar.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>

#include <fpv_3d_nav/action/plan_path.hpp>
#include <fpv_3d_nav/msg/trajectory3_d.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ob = ompl::base;
namespace og = ompl::geometric;

namespace fpv_3d_nav
{

struct Point3 { double x, y, z; };

// One rejected planning candidate collected during planToGoal: the
// resampled samples that failed the post-plan collision re-check, plus the
// individual colliding samples. Published as RViz markers when the whole
// PlanPath request fails (see publishFailureMarkers / "Failed Paths"
// display in fpv.rviz).
struct RejectedCandidate
{
  std::vector<double> x, y, z;
  std::vector<Point3> collisions;
};

// Failure details for RViz visualization, collected across all planToGoal
// attempts of one PlanPath goal.
struct FailureInfo
{
  bool has_focus = false;
  double focus_x = 0.0, focus_y = 0.0, focus_z = 0.0;
  std::vector<RejectedCandidate> rejected;
};

class PathPlanner3D : public rclcpp::Node
{
public:
  using PlanPath = fpv_3d_nav::action::PlanPath;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PlanPath>;

  explicit PathPlanner3D(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // --- octomap ingestion (B2) ---
  void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg);
  std::shared_ptr<octomap::ColorOcTree> getOctreeSnapshot() const;
  std::shared_ptr<const std::unordered_set<uint64_t>> getSolidSnapshot() const;

  // --- PlanPath action server (B5) ---
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const PlanPath::Goal>);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle>);
  void handle_accepted(std::shared_ptr<GoalHandle>);
  void execute(std::shared_ptr<GoalHandle> goal_handle);

  // --- planning core (B3/B4) ---
  bool planToGoal(
    const geometry_msgs::msg::PoseStamped & goal,
    double tol_xy, double tol_z, double timeout,
    fpv_3d_nav::msg::Trajectory3D & out_traj, std::string & out_message,
    int attempt = 0, FailureInfo * fail = nullptr);

  // RViz failure-path visualization: rejected candidate paths + colliding
  // samples + reason text as markers on failed_marker_topic (called when a
  // PlanPath goal fails; the display is cleared at the start of every goal).
  void publishFailureMarkers(const std::string & reason, const FailureInfo & fail);

  bool getStartPose(double & x, double & y, double & z, std::string & err);

  static void timeParameterize(
    const std::vector<Point3> & path, double dt, double v_max, double a_max,
    fpv_3d_nav::msg::Trajectory3D & out);

  // --- parameters ---
  double robot_radius_;
  std::string unknown_policy_;
  double min_occupancy_;
  double v_max_, a_max_, jerk_max_;
  double plan_timeout_;
  int replan_max_attempts_;
  double replan_radius_scale_;
  std::string planner_name_;
  double workspace_margin_;
  double resample_dt_;
  bool use_bounds_param_;
  double bmin_x_, bmin_y_, bmin_z_, bmax_x_, bmax_y_, bmax_z_;
  std::string octomap_topic_, traj_topic_, path_topic_;

  // --- octree (snapshot semantics; swapped under mutex on each map message) ---
  mutable std::mutex octree_mutex_;
  std::shared_ptr<octomap::ColorOcTree> octree_;
  std::atomic<uint64_t> octree_version_{0};
  // Solid-cluster filter rebuilt with each tree swap: occupied cells whose
  // 26-connected component has >= min_component_voxels cells block; smaller
  // clusters are stereo-noise specks. The /octomap_binary wire format is
  // 2-bit-per-node (graded probabilities never arrive -- see
  // collision_check.hpp), so this is what separates noise from obstacles.
  std::shared_ptr<const std::unordered_set<uint64_t>> solid_voxels_;
  int min_component_voxels_;

  // --- TF2 (start state) ---
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // --- I/O ---
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  rclcpp::Publisher<fpv_3d_nav::msg::Trajectory3D>::SharedPtr traj_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  // Failure-path markers (see publishFailureMarkers).
  std::string failed_marker_topic_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr failed_pub_;
  std::atomic<uint64_t> failure_seq_{0};
  rclcpp_action::Server<PlanPath>::SharedPtr action_server_;
};

PathPlanner3D::PathPlanner3D(const rclcpp::NodeOptions & options)
: rclcpp::Node("path_planner_3d", options),
  tf_buffer_(this->get_clock())
{
  robot_radius_ = declare_parameter("robot_radius", 0.45);
  unknown_policy_ = declare_parameter("unknown_policy", std::string("free"));
  // Mapped cells block only at/above this occupancy probability (RTAB-Map
  // log-odds model; see collision_check.hpp). 0.8 ignores weakly observed
  // stereo-noise specks while real obstacles (saturated ~0.99) still block.
  // NOTE: over /octomap_binary every occupied cell arrives as ~0.971 (the
  // wire format is binary), so the solid-cluster filter below is the filter
  // that actually rejects noise; this threshold is kept as a secondary knob.
  min_occupancy_ = declare_parameter("min_occupancy", 0.8);
  // Occupied cells in connected components smaller than this many voxels are
  // treated as stereo noise and do not block (collision_check.hpp). Real
  // obstacles in this world (columns, panels, ground) are >=180 voxels at
  // 5 cm; observed noise clusters are <=15 voxels.
  min_component_voxels_ = declare_parameter("min_component_voxels", 64);
  v_max_ = declare_parameter("v_max", 0.5);
  a_max_ = declare_parameter("a_max", 2.0);
  jerk_max_ = declare_parameter("jerk_max", 4.0);
  plan_timeout_ = declare_parameter("plan_timeout", 2.0);
  replan_max_attempts_ = declare_parameter("replan_max_attempts", 2);
  replan_radius_scale_ = declare_parameter("replan_radius_scale", 1.5);
  planner_name_ = declare_parameter("planner", std::string("informed_rrtstar"));
  workspace_margin_ = declare_parameter("workspace_margin", 2.0);
  resample_dt_ = declare_parameter("resample_dt", 0.05);
  use_bounds_param_ = declare_parameter("use_bounds_param", false);
  bmin_x_ = declare_parameter("bounds_min_x", -10.0);
  bmin_y_ = declare_parameter("bounds_min_y", -10.0);
  bmin_z_ = declare_parameter("bounds_min_z", -0.5);
  bmax_x_ = declare_parameter("bounds_max_x", 10.0);
  bmax_y_ = declare_parameter("bounds_max_y", 10.0);
  bmax_z_ = declare_parameter("bounds_max_z", 5.0);
  octomap_topic_ = declare_parameter("octomap_topic", std::string("/octomap_binary"));
  traj_topic_ = declare_parameter("traj_topic", std::string("/traj3d/trajectory"));
  path_topic_ = declare_parameter("path_topic", std::string("/traj3d/path"));

  // Match the RTAB-Map octomap publisher QoS (RELIABLE + TRANSIENT_LOCAL) so the
  // latched map is available immediately at startup.
  rclcpp::QoS octomap_qos(1);
  octomap_qos.reliable();
  octomap_qos.transient_local();
  octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
    octomap_topic_, octomap_qos,
    std::bind(&PathPlanner3D::octomapCallback, this, std::placeholders::_1));

  // Match the executor's subscription QoS (RELIABLE + TRANSIENT_LOCAL, depth 10)
  // so the latched trajectory is available even if the executor subscribes late.
  rclcpp::QoS traj_qos(10);
  traj_qos.reliable();
  traj_qos.transient_local();
  traj_pub_ = create_publisher<fpv_3d_nav::msg::Trajectory3D>(traj_topic_, traj_qos);
  // RViz cannot render the custom Trajectory3D message; mirror the planned
  // samples as a nav_msgs/Path for the fpv.rviz "3D Trajectory" display (C2).
  path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, traj_qos);
  // Failure-path markers for the fpv.rviz "Failed Paths" display: rejected
  // candidate paths + colliding samples + reason text, published whenever a
  // PlanPath goal fails. Same QoS as the trajectory mirror so RViz (Transient
  // Local) picks up the latest failure even when it starts late.
  failed_marker_topic_ = declare_parameter(
    "failed_marker_topic", std::string("/traj3d/failed_path"));
  failed_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    failed_marker_topic_, traj_qos);

  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_, this);

  action_server_ = rclcpp_action::create_server<PlanPath>(
    this, "traj3d/plan",
    std::bind(&PathPlanner3D::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&PathPlanner3D::handle_cancel, this, std::placeholders::_1),
    std::bind(&PathPlanner3D::handle_accepted, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "path_planner_3d started (planner=%s robot_radius=%.2f unknown_policy=%s min_occupancy=%.2f min_component_voxels=%d v_max=%.2f a_max=%.2f)",
    planner_name_.c_str(), robot_radius_, unknown_policy_.c_str(), min_occupancy_,
    min_component_voxels_, v_max_, a_max_);
}

void PathPlanner3D::octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg)
{
  octomap::AbstractOcTree * tree = octomap_msgs::msgToMap(*msg);
  if (tree == nullptr) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "failed to deserialize /octomap_binary message");
    return;
  }
  octomap::ColorOcTree * color_tree = dynamic_cast<octomap::ColorOcTree *>(tree);
  if (color_tree == nullptr) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "octomap message is not a ColorOcTree (this planner requires one); ignoring");
    delete tree;
    return;
  }
  auto new_tree = std::shared_ptr<octomap::ColorOcTree>(color_tree);
  // Rebuild the solid-cluster filter for the new tree BEFORE swapping (keeps
  // the map callback short under the mutex; an in-flight plan keeps using its
  // own snapshot pair).
  auto new_solid = std::make_shared<const std::unordered_set<uint64_t>>(
    buildSolidVoxels(new_tree, min_component_voxels_));
  {
    std::lock_guard<std::mutex> lock(octree_mutex_);
    // shared_ptr takes ownership; the previous tree is freed when its last
    // snapshot reference drops (an in-flight plan keeps using its own copy).
    octree_ = new_tree;
    solid_voxels_ = new_solid;
  }
  const uint64_t version = octree_version_.fetch_add(1) + 1;
  RCLCPP_DEBUG(
    get_logger(), "octomap updated (v%lu, resolution %.3f m)",
    static_cast<unsigned long>(version), color_tree->getResolution());
}

std::shared_ptr<octomap::ColorOcTree> PathPlanner3D::getOctreeSnapshot() const
{
  std::lock_guard<std::mutex> lock(octree_mutex_);
  return octree_;
}

std::shared_ptr<const std::unordered_set<uint64_t>> PathPlanner3D::getSolidSnapshot() const
{
  std::lock_guard<std::mutex> lock(octree_mutex_);
  return solid_voxels_;
}

bool PathPlanner3D::getStartPose(double & x, double & y, double & z, std::string & err)
{
  try {
    const geometry_msgs::msg::TransformStamped tf =
      tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    z = tf.transform.translation.z;
    return true;
  } catch (const tf2::TransformException & ex) {
    err = std::string("TF map->base_link unavailable: ") + ex.what();
    return false;
  }
}

rclcpp_action::GoalResponse PathPlanner3D::handle_goal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const PlanPath::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PathPlanner3D::handle_cancel(std::shared_ptr<GoalHandle>)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PathPlanner3D::handle_accepted(std::shared_ptr<GoalHandle> goal_handle)
{
  // OMPL solve is blocking; run it on a worker thread so the executor keeps
  // servicing subscriptions / timers.
  std::thread([this, goal_handle]() {this->execute(goal_handle);}).detach();
}

void PathPlanner3D::execute(std::shared_ptr<GoalHandle> goal_handle)
{
  RCLCPP_INFO(get_logger(), "plan goal received");

  // Clear failure markers left over from the previous goal.
  {
    visualization_msgs::msg::MarkerArray clear_arr;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    clear_arr.markers.push_back(clear);
    failed_pub_->publish(clear_arr);
  }

  auto result = std::make_shared<PlanPath::Result>();
  fpv_3d_nav::msg::Trajectory3D traj;
  std::string message;
  FailureInfo fail;

  auto feedback = std::make_shared<PlanPath::Feedback>();
  feedback->status = "planning";
  goal_handle->publish_feedback(feedback);

  const auto goal_msg = goal_handle->get_goal();
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = planToGoal(
    goal_msg->goal, goal_msg->goal_tolerance_xy, goal_msg->goal_tolerance_z,
    goal_msg->plan_timeout, traj, message, 0, &fail);
  const auto t1 = std::chrono::steady_clock::now();
  const double latency = std::chrono::duration<double>(t1 - t0).count();

  if (!ok) {
    result->success = false;
    result->message = message;
    RCLCPP_WARN(get_logger(), "planning failed (%.2f s): %s", latency, message.c_str());
    publishFailureMarkers(message, fail);
    goal_handle->abort(result);
    return;
  }

  // Hand the trajectory to the executor.
  traj_pub_->publish(traj);

  // RViz mirror of the planned samples (nav_msgs/Path, same QoS).
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = traj.header.frame_id;
    path_msg.header.stamp = traj.header.stamp;
    path_msg.poses.reserve(traj.x.size());
    for (size_t i = 0; i < traj.x.size(); ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = traj.header.frame_id;
      ps.header.stamp = traj.header.stamp;
      ps.pose.position.x = traj.x[i];
      ps.pose.position.y = traj.y[i];
      ps.pose.position.z = traj.z[i];
      ps.pose.orientation.w = 1.0;
      path_msg.poses.push_back(ps);
    }
    path_pub_->publish(path_msg);
  }

  double path_len = 0.0;
  for (size_t i = 1; i < traj.x.size(); ++i) {
    const double dx = traj.x[i] - traj.x[i - 1];
    const double dy = traj.y[i] - traj.y[i - 1];
    const double dz = traj.z[i] - traj.z[i - 1];
    path_len += std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  result->success = true;
  result->message = message;
  result->trajectory = traj;
  RCLCPP_INFO(
    get_logger(),
    "plan succeeded (%.2f s, %lu samples, %.2f m): %s",
    latency, static_cast<unsigned long>(traj.time_sec.size()), path_len, message.c_str());
  goal_handle->succeed(result);
}

bool PathPlanner3D::planToGoal(
  const geometry_msgs::msg::PoseStamped & goal,
  double tol_xy, double tol_z, double timeout,
  fpv_3d_nav::msg::Trajectory3D & out_traj, std::string & out_message,
  int attempt, FailureInfo * fail)
{
  (void)tol_xy;  // goal-region sampling is a follow-up; v1 targets the exact point
  (void)tol_z;

  // Point the RViz failure marker at whatever blocked this request (start,
  // goal or the collision centroid is added by buildAndCheck's caller).
  auto setFocus = [fail](double fx, double fy, double fz) {
    if (fail != nullptr) {
      fail->has_focus = true;
      fail->focus_x = fx;
      fail->focus_y = fy;
      fail->focus_z = fz;
    }
  };

  // Re-read v_max per plan so `ros2 param set /path_planner_3d v_max <m/s>`
  // takes effect on the next goal without a restart (same per-goal pattern
  // as nav_goal_node's parameters).
  get_parameter("v_max", v_max_);

  auto tree = getOctreeSnapshot();
  if (!tree) {
    out_message = "no octomap received yet (is RTAB-Map running and publishing " + octomap_topic_ + "?)";
    setFocus(goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
    return false;
  }
  // Solid-cluster filter matching the tree snapshot (noise specks ignored).
  auto solid = getSolidSnapshot();

  double sx, sy, sz;
  std::string err;
  if (!getStartPose(sx, sy, sz, err)) {
    out_message = err;
    return false;
  }
  RCLCPP_DEBUG(get_logger(), "start (map): %.2f %.2f %.2f -> goal %.2f %.2f %.2f",
    sx, sy, sz, goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);

  // --- collision radii for this attempt --------------------------------
  // Base clearance, inflated per retry (replan_radius_scale_^attempt), then
  // CAPPED by the start's ground clearance so the sphere cannot reach the
  // ground: the lowest mapped cell proxies ground level (RTAB-Map maps the
  // ground plane). Without the cap the retry inflation (0.45 -> 0.68 ->
  // 1.01 m) drives the sphere into the ground at low AGL, making every
  // attempt a guaranteed failure (observed 2026-12-31: r=1.01 m sphere at
  // 1.0 m AGL intersects the ground cells).
  double tree_zmin = 0.0;
  {
    double mn_x, mn_y, mn_z, mx_x, mx_y, mx_z;
    tree->getMetricMin(mn_x, mn_y, mn_z);
    tree_zmin = mn_z;
  }
  const double ground_clear = sz - tree_zmin;   // start AGL above lowest cell
  if (ground_clear < robot_radius_ + 0.05) {
    out_message = "start too close to the ground (" +
      std::to_string(ground_clear) + " m above the lowest mapped cell, robot "
      "radius " + std::to_string(robot_radius_) + " m) -- climb first";
    setFocus(sx, sy, sz);
    return false;
  }
  double radius = robot_radius_ * std::pow(replan_radius_scale_, attempt);
  radius = std::min(radius, ground_clear - 0.10);
  const std::string policy = unknown_policy_;

  // Segment-bulge correction: OMPL validates STATES spaced <= planner_range
  // apart, but the emitted trajectory is resampled at resample_dt and every
  // resampled point is post-checked -- segment interiors dip below `radius`
  // between two valid states (two states exactly `radius` from a cell have
  // their midpoint at sqrt(radius^2 - (range/2)^2)). Validating with
  // sqrt(radius^2 + (range/2)^2) + 1 cm guarantees every point of every
  // segment stays >= `radius` from occupied cells, so the post-check agrees
  // with the search instead of rejecting it (2026-12-31 column-forest
  // failure: every solve rejected 14-29/158 samples on segment interiors).
  const double planner_range = std::min(robot_radius_, 0.4);
  const double radius_valid =
    std::sqrt(radius * radius + 0.25 * planner_range * planner_range) + 0.01;

  // --- fail-fast pre-checks (avoid burning solve time on doomed requests) --
  if (!sphereFree(tree, sx, sy, sz, radius_valid, policy, min_occupancy_, solid.get())) {
    out_message = "start inside obstacle keep-out (" +
      std::to_string(radius_valid) + " m sphere at (" +
      std::to_string(sx) + ", " + std::to_string(sy) + ", " + std::to_string(sz) +
      ") -- move the copter clear of mapped obstacles";
    setFocus(sx, sy, sz);
    return false;
  }
  if (!sphereFree(tree, goal.pose.position.x, goal.pose.position.y,
                  goal.pose.position.z, radius_valid, policy, min_occupancy_, solid.get())) {
    out_message = "goal inside obstacle keep-out -- click a goal away from "
                  "mapped obstacles";
    setFocus(goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
    return false;
  }

  // --- state space + bounds (AABB from octree extents + margin) ---
  auto space = std::make_shared<ob::RealVectorStateSpace>(3);
  double xmin, ymin, zmin, xmax, ymax, zmax;
  if (use_bounds_param_) {
    xmin = bmin_x_; ymin = bmin_y_; zmin = bmin_z_;
    xmax = bmax_x_; ymax = bmax_y_; zmax = bmax_z_;
  } else {
    double mn_x, mn_y, mn_z, mx_x, mx_y, mx_z;
    tree->getMetricMin(mn_x, mn_y, mn_z);
    tree->getMetricMax(mx_x, mx_y, mx_z);
    xmin = mn_x - workspace_margin_;
    ymin = mn_y - workspace_margin_;
    zmin = mn_z - workspace_margin_;
    xmax = mx_x + workspace_margin_;
    ymax = mx_y + workspace_margin_;
    zmax = mx_z + workspace_margin_;
  }
  // Always include start + goal (with a little slack) so they are reachable.
  const double slack = 1.0;
  xmin = std::min(xmin, std::min(sx, goal.pose.position.x) - slack);
  xmax = std::max(xmax, std::max(sx, goal.pose.position.x) + slack);
  ymin = std::min(ymin, std::min(sy, goal.pose.position.y) - slack);
  ymax = std::max(ymax, std::max(sy, goal.pose.position.y) + slack);
  zmin = std::min(zmin, std::min(sz, goal.pose.position.z) - slack);
  zmax = std::max(zmax, std::max(sz, goal.pose.position.z) + slack);

  ob::RealVectorBounds bounds(3);
  bounds.setLow(0, xmin); bounds.setHigh(0, xmax);
  bounds.setLow(1, ymin); bounds.setHigh(1, ymax);
  bounds.setLow(2, zmin); bounds.setHigh(2, zmax);
  space->as<ob::RealVectorStateSpace>()->setBounds(bounds);

  // --- validity checker (sphere over the octree snapshot) ---
  auto si = std::make_shared<ob::SpaceInformation>(space);
  // States are validated with the bulge-corrected radius_valid (computed
  // above): combined with planner_range this guarantees every point of the
  // resampled trajectory stays >= `radius` from occupied cells, so the
  // post-check below agrees with the search. Bounded collision-aware
  // replan: each retry inflates the clearance sphere
  // (replan_radius_scale_^attempt, ground-capped) so the search steers
  // further from mapped obstacles.
  auto tree_snap = tree;  // keep the snapshot alive for the duration of the solve
  std::atomic<uint64_t> validity_calls{0};
  const double min_occ = min_occupancy_;  // lambda captures need a plain local
  si->setStateValidityChecker(
    [tree_snap, solid, radius_valid, policy, min_occ, &validity_calls](const ob::State * state) -> bool {
      validity_calls.fetch_add(1, std::memory_order_relaxed);
      const auto * sv = state->as<ob::RealVectorStateSpace::StateType>();
      return sphereFree(tree_snap, sv->values[0], sv->values[1], sv->values[2], radius_valid, policy, min_occ, solid.get());
    });
  si->setup();

  // --- planner ---
  // Dense states: range <= robot_radius guarantees no segment can cross a thin
  // obstacle without a state landing inside the inflated obstacle (sphere check).
  ob::PlannerPtr planner;
  if (planner_name_ == "rrtstar") {
    auto p = std::make_shared<og::RRTstar>(si);
    p->setRange(planner_range);
    planner = p;
  } else {
    if (planner_name_ != "informed_rrtstar") {
      RCLCPP_WARN(
        get_logger(), "planner '%s' not wired in v1; falling back to informed_rrtstar",
        planner_name_.c_str());
    }
    auto p = std::make_shared<og::InformedRRTstar>(si);
    p->setRange(planner_range);
    planner = p;
  }

  og::SimpleSetup ss(si);
  ss.setPlanner(planner);

  // --- start + goal states ---
  ob::ScopedState<> start_state(si);
  ob::ScopedState<> goal_state(si);
  start_state[0] = sx; start_state[1] = sy; start_state[2] = sz;
  goal_state[0] = goal.pose.position.x;
  goal_state[1] = goal.pose.position.y;
  goal_state[2] = goal.pose.position.z;
  ss.setStartAndGoalStates(start_state, goal_state);

  // --- solve ---
  const double solve_timeout = (timeout > 0.0) ? timeout : plan_timeout_;
  ob::PlannerStatus status = ss.solve(solve_timeout);
  if (!status) {
    out_message = "OMPL found no collision-free path within " +
      std::to_string(solve_timeout) + " s";
    setFocus(goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
    return false;
  }

  // --- extract raw waypoints (every state the search validated) ---
  auto extractWaypoints = [](og::PathGeometric & p) {
    std::vector<Point3> wps;
    wps.reserve(p.getStates().size());
    for (ob::State * s : p.getStates()) {
      const auto * sv = s->as<ob::RealVectorStateSpace::StateType>();
      wps.push_back({sv->values[0], sv->values[1], sv->values[2]});
    }
    return wps;
  };
  og::PathGeometric path = ss.getSolutionPath();
  const size_t raw_waypoints = path.getStates().size();
  const std::vector<Point3> raw_wps = extractWaypoints(path);
  if (raw_wps.empty()) {
    out_message = "solver returned an empty path";
    return false;
  }

  // --- simplify (vertex reduction), then VALIDATE + fall back ---
  // reduceVertices only guarantees vertex validity; its shortcut segments can
  // clip obstacles between waypoints (observed 2026-12-29: 2-13/107-193
  // colliding samples on re-check after 21 raw waypoints collapsed to 2).
  // So: simplify, re-check the emitted samples against the SAME snapshot the
  // search used; on collision fall back to the raw path (short segments,
  // every state search-validated); reject only if the raw path also collides.
  og::PathGeometric simp = path;
  try {
    og::PathSimplifier simplifier(si);
    simplifier.reduceVertices(simp);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "PathSimplifier threw (%s) -- using raw path", e.what());
  }
  std::vector<Point3> simp_wps = extractWaypoints(simp);
  if (simp_wps.empty()) {
    simp_wps = raw_wps;
  }

  // Time parameterization + fixed-dt resampling (B4) + post-hoc collision
  // re-check of the emitted samples (B4 acceptance). True when collision-free.
  // Also tracks the colliding samples' centroid so the failure message can
  // say WHERE the path is blocked (actionable for the caller/user).
  double coll_cx = 0.0, coll_cy = 0.0, coll_cz = 0.0;
  auto buildAndCheck = [&](const std::vector<Point3> & wps, size_t & collisions) -> bool {
    timeParameterize(wps, resample_dt_, v_max_, a_max_, out_traj);
    out_traj.header.frame_id = "map";
    out_traj.header.stamp = this->now();
    out_traj.planner = "ompl-" + planner_name_;
    out_traj.max_vel = v_max_;
    collisions = 0;
    coll_cx = coll_cy = coll_cz = 0.0;
    std::vector<Point3> coll_pts;
    for (size_t i = 0; i < out_traj.x.size(); ++i) {
      if (!sphereFree(tree, out_traj.x[i], out_traj.y[i], out_traj.z[i], radius, policy, min_occupancy_, solid.get())) {
        if (collisions == 0) {
          RCLCPP_WARN(get_logger(), "collision at sample %zu: (%.2f, %.2f, %.2f)",
            i, out_traj.x[i], out_traj.y[i], out_traj.z[i]);
        }
        ++collisions;
        coll_cx += out_traj.x[i];
        coll_cy += out_traj.y[i];
        coll_cz += out_traj.z[i];
        coll_pts.push_back({out_traj.x[i], out_traj.y[i], out_traj.z[i]});
      }
    }
    // Keep the rejected candidate for RViz failure-path visualization.
    if (fail != nullptr && collisions > 0) {
      RejectedCandidate cand;
      cand.x = out_traj.x;
      cand.y = out_traj.y;
      cand.z = out_traj.z;
      cand.collisions = std::move(coll_pts);
      fail->rejected.push_back(std::move(cand));
      // Point the failure text at the blockage centroid.
      const double cn = std::max<size_t>(collisions, 1);
      setFocus(coll_cx / cn, coll_cy / cn, coll_cz / cn);
    }
    return collisions == 0;
  };

  size_t collisions = 0;
  bool used_simplified = true;
  if (!buildAndCheck(simp_wps, collisions)) {
    RCLCPP_WARN(
      get_logger(),
      "simplified path collides (%zu samples) -- falling back to raw path (%zu waypoints)",
      collisions, raw_wps.size());
    used_simplified = false;
    if (!buildAndCheck(raw_wps, collisions)) {
      if (attempt < replan_max_attempts_) {
        RCLCPP_WARN(
          get_logger(),
          "post-plan re-check: %zu/%zu samples collide -- replanning "
          "(attempt %d/%d, clearance radius %.2f m)",
          collisions, out_traj.x.size(), attempt + 1, replan_max_attempts_,
          robot_radius_ * std::pow(replan_radius_scale_, attempt + 1));
        return planToGoal(
          goal, tol_xy, tol_z, timeout, out_traj, out_message, attempt + 1, fail);
      }
      const double cn = std::max<size_t>(collisions, 1);
      const double bcx = coll_cx / cn, bcy = coll_cy / cn, bcz = coll_cz / cn;
      RCLCPP_ERROR(
        get_logger(),
        "post-plan re-check found %zu/%zu colliding samples after %d "
        "attempt(s) -- no collision-free path found (plan rejected); "
        "blocked near (%.2f, %.2f, %.2f)",
        collisions, out_traj.x.size(), attempt + 1, bcx, bcy, bcz);
      out_message = "post-plan re-check: " + std::to_string(collisions) +
        "/" + std::to_string(out_traj.x.size()) + " colliding samples after " +
        std::to_string(attempt + 1) + " attempt(s) (plan rejected) -- blocked near (" +
        std::to_string(bcx) + ", " + std::to_string(bcy) + ", " +
        std::to_string(bcz) + ")";
      return false;
    }
  }

  const std::vector<Point3> & waypoints = used_simplified ? simp_wps : raw_wps;
  double path_len = 0.0;
  for (size_t i = 1; i < waypoints.size(); ++i) {
    const double dx = waypoints[i].x - waypoints[i - 1].x;
    const double dy = waypoints[i].y - waypoints[i - 1].y;
    const double dz = waypoints[i].z - waypoints[i - 1].z;
    path_len += std::sqrt(dx * dx + dy * dy + dz * dz);
  }
  out_message =
    "planned " + std::to_string(waypoints.size()) + " waypoints (raw " +
    std::to_string(raw_waypoints) + ")" +
    (used_simplified ? "" : " -- RAW fallback (simplification collided)") +
    ", len " + std::to_string(path_len) +
    " m, " + std::to_string(out_traj.x.size()) + " samples, validity checks " +
    std::to_string(validity_calls.load()) + ", collisions " + std::to_string(collisions);
  return true;
}

// Publish the failure of one PlanPath goal as RViz markers on
// failed_marker_topic ("Failed Paths" display in fpv.rviz):
//   - one red polyline per rejected candidate (the resampled samples that
//     failed the post-plan collision re-check),
//   - orange spheres on the individual colliding samples,
//   - a yellow dot + red reason text at the focus point (collision centroid,
//     requested goal or start -- whatever blocked the request).
// Markers persist (lifetime 0) until the next goal clears them (DELETEALL in
// execute()).
void PathPlanner3D::publishFailureMarkers(
  const std::string & reason, const FailureInfo & fail)
{
  using visualization_msgs::msg::Marker;
  using visualization_msgs::msg::MarkerArray;

  MarkerArray arr;
  std_msgs::msg::Header header;
  header.frame_id = "map";
  header.stamp = this->now();

  int next_id = static_cast<int>(failure_seq_.fetch_add(1000));

  for (const auto & cand : fail.rejected) {
    if (cand.x.size() >= 2) {
      Marker line;
      line.header = header;
      line.ns = "failed_path";
      line.id = next_id++;
      line.type = Marker::LINE_LIST;
      line.action = Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.04;  // line width [m]
      line.color.r = 1.0;
      line.color.g = 0.25;
      line.color.b = 0.25;
      line.color.a = 0.9;
      line.points.reserve(2 * (cand.x.size() - 1));
      for (size_t i = 0; i + 1 < cand.x.size(); ++i) {
        geometry_msgs::msg::Point a, b;
        a.x = cand.x[i]; a.y = cand.y[i]; a.z = cand.z[i];
        b.x = cand.x[i + 1]; b.y = cand.y[i + 1]; b.z = cand.z[i + 1];
        line.points.push_back(a);
        line.points.push_back(b);
      }
      arr.markers.push_back(line);
    }
    // Colliding samples as spheres (capped to bound the message size).
    size_t spheres = 0;
    for (const auto & p : cand.collisions) {
      if (spheres++ >= 64) {
        break;
      }
      Marker s;
      s.header = header;
      s.ns = "failed_collision";
      s.id = next_id++;
      s.type = Marker::SPHERE;
      s.action = Marker::ADD;
      s.pose.position.x = p.x;
      s.pose.position.y = p.y;
      s.pose.position.z = p.z;
      s.pose.orientation.w = 1.0;
      s.scale.x = s.scale.y = s.scale.z = 0.18;  // sphere diameter [m]
      s.color.r = 1.0;
      s.color.g = 0.5;
      s.color.b = 0.1;
      s.color.a = 0.9;
      arr.markers.push_back(s);
    }
  }

  if (fail.has_focus) {
    Marker dot;
    dot.header = header;
    dot.ns = "failed_path";
    dot.id = next_id++;
    dot.type = Marker::SPHERE;
    dot.action = Marker::ADD;
    dot.pose.position.x = fail.focus_x;
    dot.pose.position.y = fail.focus_y;
    dot.pose.position.z = fail.focus_z;
    dot.pose.orientation.w = 1.0;
    dot.scale.x = dot.scale.y = dot.scale.z = 0.15;
    dot.color.r = 1.0;
    dot.color.g = 0.9;
    dot.color.b = 0.2;
    dot.color.a = 1.0;
    arr.markers.push_back(dot);

    Marker text;
    text.header = header;
    text.ns = "failed_path";
    text.id = next_id++;
    text.type = Marker::TEXT_VIEW_FACING;
    text.action = Marker::ADD;
    text.pose.position.x = fail.focus_x;
    text.pose.position.y = fail.focus_y;
    text.pose.position.z = fail.focus_z + 0.45;  // float above the point
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.30;  // text height [m]
    text.color.r = 1.0;
    text.color.g = 0.3;
    text.color.b = 0.3;
    text.color.a = 1.0;
    std::string t = reason;
    if (t.size() > 96) {
      t = t.substr(0, 93) + "...";
    }
    text.text = t;
    arr.markers.push_back(text);
  }

  if (!arr.markers.empty()) {
    failed_pub_->publish(arr);
  }
}

// Trapezoidal velocity profile along the path arc length, resampled at fixed dt.
void PathPlanner3D::timeParameterize(
  const std::vector<Point3> & path, double dt, double v_max, double a_max,
  fpv_3d_nav::msg::Trajectory3D & out)
{
  out.time_sec.clear();
  out.x.clear();
  out.y.clear();
  out.z.clear();
  out.vx.clear();
  out.vy.clear();
  out.vz.clear();

  const size_t n = path.size();
  if (n == 0) {
    return;
  }
  if (n == 1) {
    out.time_sec.push_back(0.0);
    out.x.push_back(path[0].x);
    out.y.push_back(path[0].y);
    out.z.push_back(path[0].z);
    out.max_vel = v_max;
    return;
  }

  // Cumulative arc length.
  std::vector<double> s(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i -1].y;
    const double dz = path[i].z - path[i - 1].z;
    s[i] = s[i - 1] + std::sqrt(dx * dx + dy * dy + dz * dz);
  }
  const double L = s.back();
  if (L < 1e-6) {
    out.time_sec.push_back(0.0);
    out.x.push_back(path[0].x);
    out.y.push_back(path[0].y);
    out.z.push_back(path[0].z);
    out.max_vel = v_max;
    return;
  }

  // Trapezoidal (or triangular if too short to reach v_max) profile.
  const double d_acc_max = v_max * v_max / (2.0 * a_max);
  double v_peak, t_acc, d_acc, t_cruise, T;
  if (2.0 * d_acc_max >= L) {
    v_peak = std::sqrt(L * a_max);
    t_acc = v_peak / a_max;
    d_acc = 0.5 * v_peak * t_acc;
    t_cruise = 0.0;
    T = 2.0 * t_acc;
  } else {
    v_peak = v_max;
    t_acc = v_max / a_max;
    d_acc = d_acc_max;
    const double d_cruise = L - 2.0 * d_acc;
    t_cruise = d_cruise / v_peak;
    T = 2.0 * t_acc + t_cruise;
  }

  auto s_of_t = [&](double t) -> double {
    if (t <= 0.0) {return 0.0;}
    if (t >= T) {return L;}
    if (t <= t_acc) {return 0.5 * a_max * t * t;}
    if (t <= t_acc + t_cruise) {return d_acc + v_peak * (t - t_acc);}
    const double td = T - t;
    return L - 0.5 * a_max * td * td;
  };

  auto pos_of_s = [&](double s_val) -> Point3 {
    if (s_val <= 0.0) {return path.front();}
    if (s_val >= L) {return path.back();}
    const auto it = std::lower_bound(s.begin(), s.end(), s_val);
    size_t hi = static_cast<size_t>(std::distance(s.begin(), it));
    if (hi == 0) {return path.front();}
    if (hi >= n) {return path.back();}
    const size_t lo = hi - 1;
    const double s0 = s[lo], s1 = s[hi];
    const double frac = (s1 > s0) ? (s_val - s0) / (s1 - s0) : 0.0;
    return Point3{
      path[lo].x + frac * (path[hi].x - path[lo].x),
      path[lo].y + frac * (path[hi].y - path[lo].y),
      path[lo].z + frac * (path[hi].z - path[lo].z),
    };
  };

  const int steps = std::max(1, static_cast<int>(std::ceil(T / dt)));
  for (int k = 0; k <= steps; ++k) {
    const double t = std::min(static_cast<double>(k) * dt, T);
    out.time_sec.push_back(t);
    const Point3 p = pos_of_s(s_of_t(t));
    out.x.push_back(p.x);
    out.y.push_back(p.y);
    out.z.push_back(p.z);
    if (t >= T) {
      break;
    }
  }
  out.max_vel = v_max;
}

}  // namespace fpv_3d_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<fpv_3d_nav::PathPlanner3D>());
  rclcpp::shutdown();
  return 0;
}