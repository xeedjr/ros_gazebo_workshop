// Copyright 2026 — Apache-2.0
//
// local_planner_3d — visibility-bounded LOCAL planner over the stereo camera
// region (GLOBAL_LOCAL_NAV_PLAN.md Phase 1). Sits between the GLOBAL planner
// (path_planner_3d, full-map OMPL) and the executor:
//
//   /traj3d/path (global nav_msgs/Path)  --\
//   /octomap_binary (live ColorOcTree)    --+--> local_planner_3d
//   TF map->base_link + map->camera_*     --/        |
//                                                   v
//                       /traj3d/local_trajectory (Trajectory3D, frame map)
//                       /traj3d/local_status      (std_msgs/String)
//
// Design (plan §4.1/§4.3):
//   - The LOCAL path lives ONLY inside the region the stereo camera can see:
//     the camera frustum (projection test with the RUNTIME camera_info
//     intrinsics) intersected with a sphere of radius `local_range` about the
//     drone. Everything outside is "unknown by definition"; the local planner
//     never commits to space it has not sensed.
//   - Re-plans on every /octomap_binary update (throttled by
//     `local_replan_min_interval`) AND on a periodic timer, so the local path
//     stays fresh as the drone moves (~2 Hz).
//   - Local goal = the furthest point ON THE GLOBAL PATH that is inside the
//     visibility region (and within `local_range - local_border_m`), so the
//     local path extends toward the global route but never past the sensing
//     horizon. Falls back to the nearest visible point (progress) when the
//     furthest point is unreachable.
//   - Local OMPL solve: RRTConnect over a small box about the drone; the state
//     validity checker is the SAME sphere model as the global planner
//     (collision_check.hpp: buildSolidVoxels noise filter + sphereFree) ANDed
//     with the visibility test, so the search only explores sensed space.
//   - Emits a short time-parameterized Trajectory3D (trapezoidal profile,
//     `local_v_max`) + a nav_msgs/Path RViz mirror, and a status string for
//     nav_goal_node's escalation logic (Phase 2).
//
// Status values on /traj3d/local_status (consumed by nav_goal_node, Phase 2):
//   ok | no_global_path | no_progress | failed: <reason> | global_path_blocked
//
// Collision model is IDENTICAL to path_planner_3d (shared collision_check.hpp,
// same robot_radius / min_component_voxels / min_occupancy defaults) so the
// local and global layers agree on what blocks. Keep those three values in
// sync with path_planner_3d.yaml (single-source rule, plan §8).

#include <rclcpp/rclcpp.hpp>

#include <octomap_msgs/msg/octomap.hpp>
#include <octomap_msgs/conversions.h>
#include <octomap/ColorOcTree.h>
#include <octomap/octomap.h>

#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>

#include "collision_check.hpp"

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>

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

class LocalPlanner3D : public rclcpp::Node
{
public:
  explicit LocalPlanner3D(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // --- input callbacks ---
  void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg);
  void globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

  // --- replan scheduling ---
  void replanTimerCallback();
  void maybeTriggerReplan();
  void doLocalPlan();  // runs on a worker thread

  // --- helpers ---
  bool getDronePose(double & x, double & y, double & z, double & yaw, std::string & err);
  bool getCameraPose(tf2::Vector3 & t, tf2::Quaternion & q, std::string & err);
  bool inFrustum(const Point3 & p, const tf2::Vector3 & cam_t,
                 const tf2::Quaternion & cam_q) const;
  bool visible(const Point3 & p, const Point3 & drone,
               const tf2::Vector3 & cam_t, const tf2::Quaternion & cam_q) const;

  static void timeParameterize(
    const std::vector<Point3> & path, double dt, double v_max, double a_max,
    fpv_3d_nav::msg::Trajectory3D & out);

  // --- parameters ---
  double robot_radius_;
  int min_component_voxels_;
  double min_occupancy_;
  std::string unknown_policy_;

  double local_range_;
  double local_border_m_;
  double local_plan_timeout_;
  double local_replan_min_interval_;
  double local_v_max_;
  double local_a_max_;
  double resample_dt_;

  std::string octomap_topic_;
  std::string global_path_topic_;
  std::string local_traj_topic_;
  std::string local_path_topic_;
  std::string local_status_topic_;
  std::string camera_info_topic_;
  std::string base_frame_;
  std::string camera_frame_;
  std::string map_frame_;

  // camera intrinsics (runtime camera_info overrides these defaults)
  double cam_fx_, cam_fy_, cam_cx_, cam_cy_;
  double cam_width_, cam_height_, cam_near_;
  mutable std::mutex cam_mutex_;
  bool cam_ready_ = false;

  // --- octree snapshot (swapped under mutex on each map message) ---
  mutable std::mutex octree_mutex_;
  std::shared_ptr<octomap::ColorOcTree> octree_;
  std::shared_ptr<const std::unordered_set<uint64_t>> solid_voxels_;

  // --- global path snapshot ---
  mutable std::mutex path_mutex_;
  std::shared_ptr<const nav_msgs::msg::Path> global_path_;
  std::atomic<bool> have_global_path_{false};

  // --- replan scheduling state ---
  std::atomic<bool> solving_{false};
  std::atomic<int64_t> last_solve_ns_{0};
  std::atomic<uint64_t> plan_seq_{0};

  // local-goal hysteresis (plan R5): keep the previous goal when the new one
  // is within local_border_m and still visible, to stop border oscillation.
  std::mutex goal_mutex_;
  bool has_last_goal_ = false;
  Point3 last_goal_{0, 0, 0};

  // --- TF2 ---
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // --- I/O ---
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Publisher<fpv_3d_nav::msg::Trajectory3D>::SharedPtr local_traj_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
};

LocalPlanner3D::LocalPlanner3D(const rclcpp::NodeOptions & options)
: rclcpp::Node("local_planner_3d", options),
  tf_buffer_(this->get_clock())
{
  // --- collision model: MUST stay identical to path_planner_3d.yaml ---
  robot_radius_ = declare_parameter("robot_radius", 0.45);
  min_component_voxels_ = declare_parameter("min_component_voxels", 64);
  min_occupancy_ = declare_parameter("min_occupancy", 0.8);
  unknown_policy_ = declare_parameter("local_unknown_policy", std::string("free"));

  // --- local planning behaviour (plan §4.7) ---
  local_range_ = declare_parameter("local_range", 4.0);
  local_border_m_ = declare_parameter("local_border_m", 0.5);
  local_plan_timeout_ = declare_parameter("local_plan_timeout", 0.5);
  local_replan_min_interval_ = declare_parameter("local_replan_min_interval", 0.4);
  local_v_max_ = declare_parameter("local_v_max", 0.5);
  local_a_max_ = declare_parameter("local_a_max", 2.0);
  resample_dt_ = declare_parameter("resample_dt", 0.05);

  // --- interfaces ---
  octomap_topic_ = declare_parameter("octomap_topic", std::string("/octomap_binary"));
  global_path_topic_ = declare_parameter("global_path_topic", std::string("/traj3d/path"));
  local_traj_topic_ = declare_parameter("local_traj_topic", std::string("/traj3d/local_trajectory"));
  local_path_topic_ = declare_parameter("local_path_topic", std::string("/traj3d/local_path"));
  local_status_topic_ = declare_parameter("local_status_topic", std::string("/traj3d/local_status"));
  camera_info_topic_ = declare_parameter("camera_info_topic",
    std::string("/stereo/stereo_camera/left/camera_info"));
  base_frame_ = declare_parameter("base_frame", std::string("base_link"));
  camera_frame_ = declare_parameter("camera_frame", std::string("camera_left_optical_link"));
  map_frame_ = declare_parameter("map_frame", std::string("map"));

  // camera intrinsics fallback (defaults = the live rectified left camera,
  // 2027-01-02: fx=fy=267.24 cx=320 cy=240 640x480). Overridden at runtime by
  // camera_info when it arrives (plan §4.1: use runtime intrinsics, not the
  // hard-coded raw-sensor values).
  cam_fx_ = declare_parameter("cam_fx", 267.24);
  cam_fy_ = declare_parameter("cam_fy", 267.24);
  cam_cx_ = declare_parameter("cam_cx", 320.0);
  cam_cy_ = declare_parameter("cam_cy", 240.0);
  cam_width_ = declare_parameter("cam_width", 640.0);
  cam_height_ = declare_parameter("cam_height", 480.0);
  cam_near_ = declare_parameter("cam_near", 0.1);

  // --- subscriptions ---
  // OctoMap: RELIABLE + TRANSIENT_LOCAL (matches RTAB-Map's publisher) so the
  // latched map is available immediately; every update is a re-plan trigger.
  rclcpp::QoS octomap_qos(1);
  octomap_qos.reliable();
  octomap_qos.transient_local();
  octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
    octomap_topic_, octomap_qos,
    std::bind(&LocalPlanner3D::octomapCallback, this, std::placeholders::_1));

  // Global path: the global planner publishes /traj3d/path RELIABLE +
  // TRANSIENT_LOCAL; subscribe the same so the latest global path is latched.
  rclcpp::QoS path_qos(10);
  path_qos.reliable();
  path_qos.transient_local();
  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    global_path_topic_, path_qos,
    std::bind(&LocalPlanner3D::globalPathCallback, this, std::placeholders::_1));

  // Camera intrinsics (best-effort; fall back to the declared defaults).
  cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_, rclcpp::SensorDataQoS(),
    std::bind(&LocalPlanner3D::cameraInfoCallback, this, std::placeholders::_1));

  // --- publishers ---
  // Local trajectory: match the executor's subscription QoS (RELIABLE +
  // TRANSIENT_LOCAL, depth 10) so the latched latest local plan is delivered.
  rclcpp::QoS traj_qos(10);
  traj_qos.reliable();
  traj_qos.transient_local();
  local_traj_pub_ = create_publisher<fpv_3d_nav::msg::Trajectory3D>(
    local_traj_topic_, traj_qos);
  // RViz mirror of the local path (nav_msgs/Path) -- RViz cannot render the
  // custom Trajectory3D message; the fpv.rviz "3D Trajectory" display type can
  // show this alongside the global path.
  local_path_pub_ = create_publisher<nav_msgs::msg::Path>(local_path_topic_, traj_qos);
  // Status for nav_goal_node escalation (Phase 2). Reliable so the orchestrator
  // always sees the latest.
  status_pub_ = create_publisher<std_msgs::msg::String>(local_status_topic_, 10);

  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_, this);

  // Re-plan timer: drives the ~2 Hz local re-plan even between OctoMap updates
  // (the drone moves, so the visibility region / local goal change). The
  // OctoMap callback also triggers re-plans (throttled), so the effective rate
  // is bounded by local_replan_min_interval.
  replan_timer_ = create_wall_timer(
    std::chrono::duration<double>(std::max(0.05, local_replan_min_interval_)),
    std::bind(&LocalPlanner3D::replanTimerCallback, this));

  RCLCPP_INFO(
    get_logger(),
    "local_planner_3d started (local_range=%.2f border=%.2f v_max=%.2f "
    "replan_min_interval=%.2f robot_radius=%.2f min_component_voxels=%d "
    "unknown_policy=%s camera_frame=%s)",
    local_range_, local_border_m_, local_v_max_, local_replan_min_interval_,
    robot_radius_, min_component_voxels_, unknown_policy_.c_str(),
    camera_frame_.c_str());
}

void LocalPlanner3D::octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg)
{
  octomap::AbstractOcTree * tree = octomap_msgs::msgToMap(*msg);
  if (tree == nullptr) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "failed to deserialize %s",
      octomap_topic_.c_str());
    return;
  }
  octomap::ColorOcTree * color_tree = dynamic_cast<octomap::ColorOcTree *>(tree);
  if (color_tree == nullptr) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "octomap message is not a ColorOcTree; ignoring");
    delete tree;
    return;
  }
  auto new_tree = std::shared_ptr<octomap::ColorOcTree>(color_tree);
  // Rebuild the solid-cluster filter BEFORE swapping (keeps the callback short;
  // an in-flight solve keeps using its own snapshot pair).
  auto new_solid = std::make_shared<const std::unordered_set<uint64_t>>(
    buildSolidVoxels(new_tree, min_component_voxels_));
  {
    std::lock_guard<std::mutex> lock(octree_mutex_);
    octree_ = new_tree;
    solid_voxels_ = new_solid;
  }
  // A fresh map is the primary re-plan trigger (plan §4.3).
  maybeTriggerReplan();
}

void LocalPlanner3D::globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  auto copy = std::make_shared<nav_msgs::msg::Path>(*msg);
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    global_path_ = copy;
  }
  have_global_path_.store(true);
  maybeTriggerReplan();
}

void LocalPlanner3D::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cam_mutex_);
  cam_fx_ = msg->k[0];
  cam_fy_ = msg->k[4];
  cam_cx_ = msg->k[2];
  cam_cy_ = msg->k[5];
  cam_width_ = static_cast<double>(msg->width);
  cam_height_ = static_cast<double>(msg->height);
  cam_ready_ = true;
}

bool LocalPlanner3D::getDronePose(double & x, double & y, double & z,
                                  double & yaw, std::string & err)
{
  try {
    const geometry_msgs::msg::TransformStamped tf =
      tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    z = tf.transform.translation.z;
    const auto & q = tf.transform.rotation;
    // yaw (z-up RH) from the quaternion.
    const double siny = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny, cosy);
    return true;
  } catch (const tf2::TransformException & ex) {
    err = std::string("TF map->base_link unavailable: ") + ex.what();
    return false;
  }
}

bool LocalPlanner3D::getCameraPose(tf2::Vector3 & t, tf2::Quaternion & q, std::string & err)
{
  try {
    const geometry_msgs::msg::TransformStamped tf =
      tf_buffer_.lookupTransform(map_frame_, camera_frame_, tf2::TimePointZero);
    t = tf2::Vector3(
      tf.transform.translation.x, tf.transform.translation.y,
      tf.transform.translation.z);
    const auto & r = tf.transform.rotation;
    q = tf2::Quaternion(r.x, r.y, r.z, r.w);
    q.normalize();
    return true;
  } catch (const tf2::TransformException & ex) {
    err = std::string("TF map->camera unavailable: ") + ex.what();
    return false;
  }
}

// Project p into the camera optical frame and test the image bounds. The
// optical frame is +x right, +y down, +z forward; u = fx*X/Z + cx,
// v = fy*Y/Z + cy. Uses the runtime intrinsics (plan §4.1).
bool LocalPlanner3D::inFrustum(const Point3 & p, const tf2::Vector3 & cam_t,
                               const tf2::Quaternion & cam_q) const
{
  double fx, fy, cx, cy, w, h, near_clip;
  {
    std::lock_guard<std::mutex> lock(cam_mutex_);
    fx = cam_fx_; fy = cam_fy_; cx = cam_cx_; cy = cam_cy_;
    w = cam_width_; h = cam_height_; near_clip = cam_near_;
  }
  // P_cam = R^T (P_map - t), where R is the map->camera rotation. Build the
  // rotation matrix from the quaternion and apply its transpose (tf2::Quaternion
  // exposes no conjugate()/vector-rotation here; Matrix3x3 is unambiguous).
  const tf2::Vector3 d(p.x - cam_t.x(), p.y - cam_t.y(), p.z - cam_t.z());
  const tf2::Matrix3x3 R(cam_q);
  const tf2::Vector3 pc = R.transpose() * d;
  if (pc.z() < near_clip) {
    return false;  // behind / too close to the camera
  }
  const double u = fx * pc.x() / pc.z() + cx;
  const double v = fy * pc.y() / pc.z() + cy;
  return (u >= 0.0 && u <= w && v >= 0.0 && v <= h);
}

// A point is "visible" if it is at the drone (start region, exempt from the
// frustum so the start state is never degenerate at the frustum apex) or
// inside the camera frustum AND within local_range.
bool LocalPlanner3D::visible(
  const Point3 & p, const Point3 & drone,
  const tf2::Vector3 & cam_t, const tf2::Quaternion & cam_q) const
{
  const double d = std::hypot(p.x - drone.x, p.y - drone.y, p.z - drone.z);
  if (d <= robot_radius_) {
    return true;  // at the drone (start region) -- always "sensed"
  }
  if (d > local_range_) {
    return false;
  }
  return inFrustum(p, cam_t, cam_q);
}

void LocalPlanner3D::replanTimerCallback()
{
  maybeTriggerReplan();
}

void LocalPlanner3D::maybeTriggerReplan()
{
  const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const int64_t min_gap =
    static_cast<int64_t>(std::max(0.05, local_replan_min_interval_) * 1e9);
  if (solving_.load()) {
    return;  // a solve is in flight; it will pick up the latest snapshot
  }
  // Throttle from the TRIGGER time with a 10% tolerance: measuring from solve
  // completion (and comparing exactly against the timer period) made the next
  // tick land a hair under min_gap, halving the effective rate to ~1.25 Hz.
  if (now - last_solve_ns_.load() < min_gap - min_gap / 10) {
    return;
  }
  last_solve_ns_.store(now);
  solving_.store(true);
  std::thread([this]() {this->doLocalPlan();}).detach();
}

void LocalPlanner3D::doLocalPlan()
{
  const auto t_start = std::chrono::steady_clock::now();
  auto finish = [&]() {
    solving_.store(false);
  };

  auto publishStatus = [&](const std::string & s) {
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
  };

  // --- inputs: octree + solid set ---
  std::shared_ptr<octomap::ColorOcTree> tree;
  std::shared_ptr<const std::unordered_set<uint64_t>> solid;
  {
    std::lock_guard<std::mutex> lock(octree_mutex_);
    tree = octree_;
    solid = solid_voxels_;
  }
  if (!tree) {
    publishStatus("failed: no octomap yet");
    finish();
    return;
  }

  // --- inputs: global path ---
  std::shared_ptr<const nav_msgs::msg::Path> gpath;
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    gpath = global_path_;
  }
  if (!gpath || gpath->poses.empty()) {
    publishStatus("no_global_path");
    finish();
    return;
  }

  // --- drone + camera pose ---
  double dx, dy, dz, dyaw;
  std::string err;
  if (!getDronePose(dx, dy, dz, dyaw, err)) {
    publishStatus("failed: " + err);
    finish();
    return;
  }
  const Point3 drone{dx, dy, dz};
  tf2::Vector3 cam_t;
  tf2::Quaternion cam_q;
  if (!getCameraPose(cam_t, cam_q, err)) {
    publishStatus("failed: " + err);
    finish();
    return;
  }

  // --- ground clearance pre-check (mirror path_planner_3d) ---
  double tree_zmin = 0.0;
  {
    double mn_x, mn_y, mn_z, mx_x, mx_y, mx_z;
    tree->getMetricMin(mn_x, mn_y, mn_z);
    tree_zmin = mn_z;
  }
  const double ground_clear = dz - tree_zmin;
  if (ground_clear < robot_radius_ + 0.05) {
    publishStatus("failed: start too close to the ground");
    finish();
    return;
  }

  // --- project the drone onto the global path; collect visible points ---
  // Find the path index nearest the drone, then walk forward collecting the
  // points that are inside the visibility region.
  std::vector<Point3> pts;
  pts.reserve(gpath->poses.size());
  for (const auto & ps : gpath->poses) {
    pts.push_back({ps.pose.position.x, ps.pose.position.y, ps.pose.position.z});
  }
  size_t nearest = 0;
  double nearest_d2 = 1e18;
  for (size_t i = 0; i < pts.size(); ++i) {
    const double ex = pts[i].x - dx, ey = pts[i].y - dy, ez = pts[i].z - dz;
    const double d2 = ex * ex + ey * ey + ez * ez;
    if (d2 < nearest_d2) {
      nearest_d2 = d2;
      nearest = i;
    }
  }

  // Visible global-path points within the approach cap (local_range - border).
  const double goal_cap = std::max(0.5, local_range_ - local_border_m_);
  std::vector<Point3> visible_pts;  // forward of the drone, in path order
  bool global_blocked = false;
  Point3 nearest_visible{dx, dy, dz};
  bool have_nearest_visible = false;
  for (size_t i = nearest; i < pts.size(); ++i) {
    const Point3 & p = pts[i];
    const double d = std::hypot(p.x - dx, p.y - dy, p.z - dz);
    // Global-path-blocked check: a visible point on the global route that is
    // itself inside a mapped solid obstacle means the global route is invalid
    // where we can see it (plan §4.5 escalation trigger 2).
    if (d <= local_range_ &&
        !sphereFree(tree, p.x, p.y, p.z, robot_radius_, unknown_policy_,
                    min_occupancy_, solid.get())) {
      global_blocked = true;
    }
    if (visible(p, drone, cam_t, cam_q) && d <= goal_cap) {
      visible_pts.push_back(p);
    }
  }

  if (global_blocked) {
    // The global route crosses a mapped obstacle inside the sensing region:
    // escalate immediately rather than plan a detour (plan §5 decision table).
    publishStatus("global_path_blocked");
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "global path crosses a mapped solid obstacle inside the visibility "
      "region -- requesting global escalation");
    finish();
    return;
  }

  if (visible_pts.empty()) {
    // No global-path point is both visible and within the approach cap: the
    // goal is beyond the sensing horizon or out of the frustum. Report no
    // progress (the drone should keep following the global path until it is
    // visible; nav_goal escalation handles a persistent state, Phase 2).
    publishStatus("no_progress");
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "no visible global-path point within %.2f m (goal beyond sensing horizon)",
      goal_cap);
    finish();
    return;
  }

  // Local goal = the furthest visible point (maximizes progress along the
  // global route). Hysteresis (R5): keep the previous goal when the new one is
  // within local_border_m and still visible, to stop border oscillation.
  Point3 goal = visible_pts.back();
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (has_last_goal_) {
      const double jump = std::hypot(
        goal.x - last_goal_.x, goal.y - last_goal_.y, goal.z - last_goal_.z);
      if (jump < local_border_m_ &&
          visible(last_goal_, drone, cam_t, cam_q)) {
        goal = last_goal_;
      }
    }
    has_last_goal_ = true;
    last_goal_ = goal;
  }

  // --- OMPL local solve (RRTConnect over a box about the drone) ---
  auto space = std::make_shared<ob::RealVectorStateSpace>(3);
  ob::RealVectorBounds bounds(3);
  bounds.setLow(0, dx - local_range_); bounds.setHigh(0, dx + local_range_);
  bounds.setLow(1, dy - local_range_); bounds.setHigh(1, dy + local_range_);
  bounds.setLow(2, std::max(tree_zmin, dz - local_range_));
  bounds.setHigh(2, dz + local_range_);
  space->as<ob::RealVectorStateSpace>()->setBounds(bounds);

  auto si = std::make_shared<ob::SpaceInformation>(space);
  // Bulge-corrected validity radius (same rationale as path_planner_3d):
  // guarantees every point of every resampled segment stays >= robot_radius_
  // from occupied cells so the post-check agrees with the search.
  const double planner_range = std::min(robot_radius_, 0.4);
  const double radius_valid =
    std::sqrt(robot_radius_ * robot_radius_ +
              0.25 * planner_range * planner_range) + 0.01;

  auto tree_snap = tree;  // keep the snapshot alive for the solve
  auto solid_snap = solid;
  std::atomic<uint64_t> validity_calls{0};
  const std::string policy = unknown_policy_;
  const double min_occ = min_occupancy_;
  const double vrange = local_range_;
  const double apex = robot_radius_;
  // Capture drone + camera for the visibility test inside the checker. The
  // checker calls back into this->inFrustum (the node outlives the solve).
  const Point3 drone_copy = drone;
  si->setStateValidityChecker(
    [this, tree_snap, solid_snap, radius_valid, policy, min_occ, &validity_calls,
     cam_t, cam_q, drone_copy, vrange, apex](const ob::State * state) -> bool {
      validity_calls.fetch_add(1, std::memory_order_relaxed);
      const auto * sv = state->as<ob::RealVectorStateSpace::StateType>();
      const double x = sv->values[0], y = sv->values[1], z = sv->values[2];
      // Collision (identical sphere model to the global planner).
      if (!sphereFree(tree_snap, x, y, z, radius_valid, policy, min_occ,
                      solid_snap.get())) {
        return false;
      }
      // Visibility: inside the camera frustum AND within local_range (the start
      // region near the drone is exempt from the frustum, matching visible()).
      const double d = std::hypot(x - drone_copy.x, y - drone_copy.y,
                                  z - drone_copy.z);
      if (d > apex) {
        if (d > vrange) {
          return false;
        }
        const Point3 pp{x, y, z};
        if (!this->inFrustum(pp, cam_t, cam_q)) {
          return false;
        }
      }
      return true;
    });
  si->setup();

  auto rr = std::make_shared<og::RRTConnect>(si);
  rr->setRange(planner_range);
  ob::PlannerPtr planner = rr;

  og::SimpleSetup ss(si);
  ss.setPlanner(planner);

  ob::ScopedState<> start_state(si);
  ob::ScopedState<> goal_state(si);
  start_state[0] = dx; start_state[1] = dy; start_state[2] = dz;
  goal_state[0] = goal.x; goal_state[1] = goal.y; goal_state[2] = goal.z;
  ss.setStartAndGoalStates(start_state, goal_state);

  ob::PlannerStatus status = ss.solve(local_plan_timeout_);
  const auto t_solve = std::chrono::steady_clock::now();

  if (!status) {
    // Fallback: try the nearest visible point (a short hop forward) so the
    // drone still makes progress when the furthest point is unreachable.
    // Find the nearest visible point to the drone among visible_pts.
    Point3 fallback = visible_pts.front();
    double best_d2 = 1e18;
    for (const auto & p : visible_pts) {
      const double ex = p.x - dx, ey = p.y - dy, ez = p.z - dz;
      const double d2 = ex * ex + ey * ey + ez * ez;
      if (d2 < best_d2) {
        best_d2 = d2;
        fallback = p;
      }
    }
    if (std::hypot(fallback.x - dx, fallback.y - dy, fallback.z - dz) > 0.3) {
      goal_state[0] = fallback.x;
      goal_state[1] = fallback.y;
      goal_state[2] = fallback.z;
      ss.clear();
      ss.setStartAndGoalStates(start_state, goal_state);
      status = ss.solve(local_plan_timeout_);
    }
  }

  if (!status) {
    publishStatus("failed: no collision-free local path within the visibility region");
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "local solve failed (goal %.2f %.2f %.2f) -- no collision-free path in "
      "the visibility region", goal.x, goal.y, goal.z);
    finish();
    return;
  }

  // --- extract waypoints, simplify, parameterize, post-check ---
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
  const std::vector<Point3> raw_wps = extractWaypoints(path);
  if (raw_wps.empty()) {
    publishStatus("failed: solver returned an empty path");
    finish();
    return;
  }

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

  // Time parameterization + post-hoc collision re-check of the emitted samples.
  fpv_3d_nav::msg::Trajectory3D traj;
  timeParameterize(simp_wps, resample_dt_, local_v_max_, local_a_max_, traj);
  traj.header.frame_id = map_frame_;
  traj.header.stamp = this->now();
  traj.planner = "local-rrtconnect";
  traj.max_vel = local_v_max_;

  size_t collisions = 0;
  for (size_t i = 0; i < traj.x.size(); ++i) {
    if (!sphereFree(tree, traj.x[i], traj.y[i], traj.z[i], robot_radius_,
                    unknown_policy_, min_occupancy_, solid.get())) {
      ++collisions;
    }
  }
  if (collisions > 0) {
    // Simplification clipped something: fall back to the raw path.
    timeParameterize(raw_wps, resample_dt_, local_v_max_, local_a_max_, traj);
    traj.header.frame_id = map_frame_;
    traj.header.stamp = this->now();
    traj.planner = "local-rrtconnect-raw";
    traj.max_vel = local_v_max_;
    collisions = 0;
    for (size_t i = 0; i < traj.x.size(); ++i) {
      if (!sphereFree(tree, traj.x[i], traj.y[i], traj.z[i], robot_radius_,
                      unknown_policy_, min_occupancy_, solid.get())) {
        ++collisions;
      }
    }
    if (collisions > 0) {
      publishStatus("failed: local path collides after simplification");
      finish();
      return;
    }
  }

  // Visibility post-check (observability): count emitted samples that fall
  // outside the visibility region (the validity checker's visibility term, no
  // collision term). Resampled samples interpolate between frustum-valid path
  // states, so violations are expected only in the near-field apex shell
  // (d just over robot_radius) and briefly during yaw-alignment turns; samples
  // outside beyond that zone would be a real leak. Phase 1 logs this for
  // verification; the executor still flies the GLOBAL trajectory, so these are
  // not flown. Strict per-sample enforcement is a Phase 2 (executor yaw-first
  // alignment) concern.
  size_t vis_out = 0;
  double max_out_d = 0.0;
  for (size_t i = 0; i < traj.x.size(); ++i) {
    const Point3 p{traj.x[i], traj.y[i], traj.z[i]};
    const double d = std::hypot(p.x - drone.x, p.y - drone.y, p.z - drone.z);
    if (d > robot_radius_ &&
        (d > local_range_ || !inFrustum(p, cam_t, cam_q))) {
      ++vis_out;
      if (d > max_out_d) {
        max_out_d = d;
      }
    }
  }
  if (vis_out > 0 && max_out_d > 1.5) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "%zu local trajectory sample(s) outside the visibility region beyond the "
      "near-field zone (max d=%.2f m) -- frustum leak during motion/turn",
      vis_out, max_out_d);
  }

  // --- publish the local trajectory + RViz mirror + status ---
  local_traj_pub_->publish(traj);

  nav_msgs::msg::Path lpath;
  lpath.header.frame_id = traj.header.frame_id;
  lpath.header.stamp = traj.header.stamp;
  lpath.poses.reserve(traj.x.size());
  for (size_t i = 0; i < traj.x.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = traj.header.frame_id;
    ps.header.stamp = traj.header.stamp;
    ps.pose.position.x = traj.x[i];
    ps.pose.position.y = traj.y[i];
    ps.pose.position.z = traj.z[i];
    ps.pose.orientation.w = 1.0;
    lpath.poses.push_back(ps);
  }
  local_path_pub_->publish(lpath);

  publishStatus("ok");

  const double latency =
    std::chrono::duration<double>(t_solve - t_start).count();
  double path_len = 0.0;
  for (size_t i = 1; i < traj.x.size(); ++i) {
    const double ex = traj.x[i] - traj.x[i - 1];
    const double ey = traj.y[i] - traj.y[i - 1];
    const double ez = traj.z[i] - traj.z[i - 1];
    path_len += std::sqrt(ex * ex + ey * ey + ez * ez);
  }
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "local plan ok (seq %lu, %.2f m, %zu samples, %.0f ms, %zu outside frustum"
    " max_d=%.2f) goal (%.2f %.2f %.2f)",
    static_cast<unsigned long>(plan_seq_.fetch_add(1) + 1), path_len,
    traj.x.size(), latency * 1000.0, vis_out, max_out_d,
    goal.x, goal.y, goal.z);

  finish();
}

// Trapezoidal velocity profile along the path arc length, resampled at fixed
// dt. Identical to path_planner_3d's timeParameterize (kept local to avoid
// touching the flight-verified global planner; factor into a shared header in
// Phase 4 if the duplication grows -- plan §4.3).
void LocalPlanner3D::timeParameterize(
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

  std::vector<double> s(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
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
  rclcpp::spin(std::make_shared<fpv_3d_nav::LocalPlanner3D>());
  rclcpp::shutdown();
  return 0;
}