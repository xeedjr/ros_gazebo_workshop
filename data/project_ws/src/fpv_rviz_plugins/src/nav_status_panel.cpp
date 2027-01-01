// Copyright 2027 — Apache-2.0
// See nav_status_panel.hpp for the panel's purpose.

#include "nav_status_panel.hpp"

#include <QColor>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QTimer>
#include <QVBoxLayout>

#include <atomic>

namespace fpv_rviz_plugins
{

using std::chrono::steady_clock;

namespace
{

// Keyword classification mirroring planner_status_node.py (checked in this
// order: fail, ok, busy; anything else is idle/grey).
bool containsAny(const QString & low, const std::vector<QString> & keys)
{
  for (const auto & k : keys) {
    if (low.contains(k)) {
      return true;
    }
  }
  return false;
}

QColor statusColor(const QString & text)
{
  const QString low = text.toLower();
  static const std::vector<QString> fail_keys = {
    QStringLiteral("fail"), QStringLiteral("error"), QStringLiteral("reject"),
    QStringLiteral("timeout"), QStringLiteral("not reached"),
    QStringLiteral("unavailable"), QStringLiteral("abort")};
  static const std::vector<QString> ok_keys = {
    QStringLiteral("arrived"), QStringLiteral("landed"), QStringLiteral("holding")};
  static const std::vector<QString> busy_keys = {
    QStringLiteral("cancel"), QStringLiteral("arm"), QStringLiteral("taking off"),
    QStringLiteral("takeoff"), QStringLiteral("solving"), QStringLiteral("requesting"),
    QStringLiteral("executing"), QStringLiteral("navigating"),
    QStringLiteral("landing"), QStringLiteral("accepted"),
    QStringLiteral("altitude"), QStringLiteral("waiting")};

  if (containsAny(low, fail_keys)) {
    return QColor(255, 85, 85);       // red
  }
  if (containsAny(low, ok_keys)) {
    return QColor(85, 255, 85);       // green
  }
  if (containsAny(low, busy_keys)) {
    return QColor(255, 230, 100);     // yellow
  }
  return QColor(200, 200, 200);       // grey
}

}  // namespace

Nav3DStatusPanel::Nav3DStatusPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setMinimumWidth(280);

  auto * layout = new QVBoxLayout(this);

  // Status topic (editable; persisted via save/load).
  auto * topic_row = new QHBoxLayout();
  auto * topic_label = new QLabel(QStringLiteral("Status topic:"), this);
  topic_edit_ = new QLineEdit(QStringLiteral("/nav/status"), this);
  topic_edit_->setToolTip(
    QStringLiteral(
      "std_msgs/String topic carrying the navigation status "
      "(nav_goal_node publishes /nav/status). Press Enter to apply."));
  connect(topic_edit_, &QLineEdit::editingFinished, this, [this]() {
    applyTopic();
    emit configChanged();
  });
  topic_row->addWidget(topic_label);
  topic_row->addWidget(topic_edit_);
  layout->addLayout(topic_row);

  // Latest nav status, colour-coded.
  status_label_ = new QLabel(this);
  status_label_->setWordWrap(true);
  status_label_->setTextFormat(Qt::RichText);
  status_label_->setText(
    QStringLiteral("<div style='color:#aaaaaa;'>initializing...</div>"));
  layout->addWidget(status_label_);

  // Node liveness of the 3-D nav stack.
  auto * nodes_title = new QLabel(QStringLiteral("3-D nav stack:"), this);
  layout->addWidget(nodes_title);
  nodes_label_ = new QLabel(this);
  nodes_label_->setWordWrap(true);
  nodes_label_->setTextFormat(Qt::RichText);
  layout->addWidget(nodes_label_);

  layout->addStretch(1);

  // GUI refresh timer (no Q_OBJECT needed: signals connect to lambdas).
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() {refresh();});
  timer_->start(500);
}

Nav3DStatusPanel::~Nav3DStatusPanel()
{
  stopRos();
}

QString Nav3DStatusPanel::getDescription() const
{
  return QStringLiteral(
    "Live status of the 3-D navigation stack: /nav/status text (colour-coded) "
    "+ liveness of the nav-chain nodes");
}

void Nav3DStatusPanel::onInitialize()
{
  startRos();
}

void Nav3DStatusPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QVariant value;
  if (config.mapGetValue(QStringLiteral("status_topic"), &value)) {
    topic_edit_->setText(value.toString());
    applyTopic();
  }
}

void Nav3DStatusPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  if (topic_edit_ != nullptr) {
    config.mapSetValue(QStringLiteral("status_topic"), topic_edit_->text());
  }
}

void Nav3DStatusPanel::startRos()
{
  if (node_ != nullptr) {
    return;
  }
  // RViz itself does not initialize rclcpp; do it once per process.
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  // Unique node name when several instances of the panel are docked.
  static std::atomic<unsigned> instance{0};
  const QString node_name = QStringLiteral("nav3d_status_panel_%1")
    .arg(instance.fetch_add(1));

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  node_ = std::make_shared<rclcpp::Node>(node_name.toStdString(), options);

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {executor_->spin();});

  applyTopic();
}

void Nav3DStatusPanel::stopRos()
{
  if (executor_ != nullptr) {
    executor_->cancel();  // makes spin() return
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  status_sub_.reset();
  node_.reset();
  executor_.reset();
}

void Nav3DStatusPanel::applyTopic()
{
  if (node_ == nullptr || topic_edit_ == nullptr) {
    return;
  }
  const std::string topic = topic_edit_->text().trimmed().toStdString();
  if (topic.empty()) {
    return;
  }
  status_sub_.reset();
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    topic, rclcpp::QoS(10),
    [this](const std_msgs::msg::String::SharedPtr msg) {onStatus(msg);});
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    have_status_ = false;
    latest_status_.clear();
  }
}

void Nav3DStatusPanel::onStatus(const std_msgs::msg::String::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  latest_status_ = msg->data;
  latest_status_time_ = steady_clock::now();
  have_status_ = true;
}

const std::vector<std::pair<std::string, QString>> & Nav3DStatusPanel::stackNodes()
{
  static const std::vector<std::pair<std::string, QString>> nodes = {
    {"path_planner_3d", QStringLiteral("3-D planner (path_planner_3d)")},
    {"nav_goal_node", QStringLiteral("goal orchestrator (nav_goal_node)")},
    {"planner_path_history_node", QStringLiteral("path history (planner_path_history_node)")},
    {"goal_bridge_node", QStringLiteral("RViz goal bridge (goal_bridge_node)")},
    {"octomap_filter_node", QStringLiteral("octomap filter (octomap_filter_node)")},
  };
  return nodes;
}

void Nav3DStatusPanel::refresh()
{
  // --- nav status line (with staleness age) ---
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (have_status_) {
      const double age_s = std::chrono::duration<double>(
        steady_clock::now() - latest_status_time_).count();
      const QString text = QString::fromStdString(latest_status_);
      status_label_->setText(
        QStringLiteral("<div style='color:%1;'><b>NAV</b> (%2s ago): %3</div>")
          .arg(statusColor(text).name())
          .arg(age_s, 0, 'f', 0)
          .arg(text.toHtmlEscaped()));
    } else {
      status_label_->setText(
        QStringLiteral(
          "<div style='color:#aaaaaa;'><b>NAV</b>: no status yet -- publish "
          "a goal on /nav/goal</div>"));
    }
  }

  // --- node liveness (existence in the ROS graph) ---
  QString nodes_html;
  if (node_ != nullptr) {
    const auto graph_nodes = node_->get_node_names();
    for (const auto & entry : stackNodes()) {
      // Graph API returns bare node names (no leading '/').
      std::string target = entry.first;
      if (!target.empty() && target[0] == '/') {
        target = target.substr(1);
      }
      bool alive = false;
      for (const auto & name : graph_nodes) {
        if (name == target) {
          alive = true;
          break;
        }
      }
      nodes_html += QStringLiteral("<div style='color:%1;'>%2: <b>%3</b></div>")
        .arg(alive ? QStringLiteral("#55ff55") : QStringLiteral("#ff5555"))
        .arg(entry.second,
          alive ? QStringLiteral("ONLINE") : QStringLiteral("OFFLINE"));
    }
  } else {
    nodes_html = QStringLiteral(
      "<div style='color:#888888;'>ROS not initialized yet</div>");
  }
  nodes_label_->setText(nodes_html);
}

}  // namespace fpv_rviz_plugins

#include <pluginlib/class_list_macros.hpp>  // NOLINT: after the class definition

PLUGINLIB_EXPORT_CLASS(fpv_rviz_plugins::Nav3DStatusPanel, rviz_common::Panel)