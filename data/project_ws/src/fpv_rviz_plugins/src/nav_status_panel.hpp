// Copyright 2027 — Apache-2.0
//
// Nav3DStatusPanel -- RViz side panel with the live status of the 3-D
// navigation stack (fpv_3d_nav / fpv_ardupilot).
//
// Shows:
//   - the latest /nav/status text (std_msgs/String from nav_goal_node),
//     colour-coded with the same keyword classification as
//     planner_status_node.py (red = failure, green = arrived, yellow = in
//     progress, grey = idle) plus a staleness age in seconds;
//   - liveness (existence in the ROS graph) of the nav-chain nodes:
//     path_planner_3d, nav_goal_node, planner_path_history_node,
//     goal_bridge_node, octomap_filter_node.
//
// The status topic is editable in the panel and persisted in the RViz config
// (save/load). The 3-D status TEXT_VIEW_FACING markers (planner_status_node)
// were removed; this docked panel is the primary at-a-glance status view.

#ifndef FPV_RVIZ_PLUGINS__NAV_STATUS_PANEL_HPP_
#define FPV_RVIZ_PLUGINS__NAV_STATUS_PANEL_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <rviz_common/panel.hpp>

class QLabel;
class QLineEdit;
class QTimer;

namespace fpv_rviz_plugins
{

class Nav3DStatusPanel : public rviz_common::Panel
{
public:
  explicit Nav3DStatusPanel(QWidget * parent = nullptr);
  ~Nav3DStatusPanel() override;

  void onInitialize() override;
  QString getDescription() const override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  void startRos();
  void stopRos();
  void applyTopic();
  void onStatus(const std_msgs::msg::String::SharedPtr msg);
  void refresh();

  // Stack nodes whose liveness is listed: (node name, display label).
  static const std::vector<std::pair<std::string, QString>> & stackNodes();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;

  // Latest /nav/status, written on the spin thread, read by the GUI timer.
  std::mutex status_mutex_;
  std::string latest_status_;
  std::chrono::steady_clock::time_point latest_status_time_{};
  bool have_status_ = false;

  QLineEdit * topic_edit_ = nullptr;
  QLabel * status_label_ = nullptr;
  QLabel * nodes_label_ = nullptr;
  QTimer * timer_ = nullptr;
};

}  // namespace fpv_rviz_plugins

#endif  // FPV_RVIZ_PLUGINS__NAV_STATUS_PANEL_HPP_