#include <QDockWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMetaObject>
#include <QPushButton>
#include <QTimer>
#include <QToolButton>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

namespace spark_rviz_ready
{
class ReadyPanel : public rviz_common::Panel
{
public:
  explicit ReadyPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * layout = new QHBoxLayout(this);
    label_ = new QLabel("Initializing RViz", this);
    label_->setWordWrap(true);
    layout->addWidget(label_);
    start_button_ = new QPushButton("Start simulation", this);
    stop_button_ = new QPushButton("Stop attempt", this);
    retry_button_ = new QPushButton("Retry from start", this);
    start_button_->setEnabled(false);
    stop_button_->setEnabled(false);
    retry_button_->setEnabled(false);
    layout->addWidget(start_button_);
    layout->addWidget(stop_button_);
    layout->addWidget(retry_button_);
  }

  void onInitialize() override
  {
    auto * context = getDisplayContext();
    auto node = context->getRosNodeAbstraction().lock()->get_raw_node();
    const auto qos = rclcpp::QoS(1).transient_local();
    ready_ = node->create_publisher<std_msgs::msg::Empty>("~/ready", qos);
    start_ = node->create_publisher<std_msgs::msg::Empty>("~/start", 1);
    stop_ = node->create_publisher<std_msgs::msg::Empty>("~/stop", 1);
    retry_ = node->create_publisher<std_msgs::msg::Empty>("~/retry", 1);
    status_ = node->create_subscription<std_msgs::msg::String>(
      "~/status", qos, [this](const std_msgs::msg::String & status) {
        QMetaObject::invokeMethod(this, [this, text = status.data]() {
          label_->setText(QString::fromStdString(text));
          start_button_->setEnabled(text == "Ready to start");
          stop_button_->setEnabled(
            text == "Simulation running" || text.rfind("Current action: ", 0) == 0);
          retry_button_->setEnabled(text.rfind("Run finished: ", 0) == 0);
        }, Qt::QueuedConnection);
      });
    connect(start_button_, &QPushButton::clicked, this, [this]() {
      start_->publish(std_msgs::msg::Empty{});
      start_button_->setEnabled(false);
      label_->setText("Start requested");
    });
    connect(stop_button_, &QPushButton::clicked, this, [this]() {
      stop_->publish(std_msgs::msg::Empty{});
      stop_button_->setEnabled(false);
      label_->setText("Stop requested");
    });
    connect(retry_button_, &QPushButton::clicked, this, [this]() {
      retry_->publish(std_msgs::msg::Empty{});
      retry_button_->setEnabled(false);
      label_->setText("Retry requested");
    });
    const auto initial_frame = context->getFrameCount();
    auto * timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this, timer, context, initial_frame]() {
      if (context->getFrameCount() > initial_frame && window()->isVisible()) {
        for (auto * parent = parentWidget(); parent; parent = parent->parentWidget()) {
          if (auto * dock = qobject_cast<QDockWidget *>(parent)) {
            if (auto * frame = qobject_cast<QMainWindow *>(dock->window())) {
              dock->setAllowedAreas(Qt::AllDockWidgetAreas);
              frame->addDockWidget(Qt::TopDockWidgetArea, dock);
              dock->show();
              if (auto * time = frame->findChild<QDockWidget *>("Time")) {
                time->hide();
              }
              // RViz's dock arrows only collapse visible panels.
              const auto arrows = frame->centralWidget()->findChildren<QToolButton *>(
                QString(), Qt::FindDirectChildrenOnly);
              for (auto * arrow : arrows) {
                arrow->setChecked(true);
              }
              frame->resizeDocks({dock}, {dock->sizeHint().height()}, Qt::Vertical);
            }
            break;
          }
        }
        ready_->publish(std_msgs::msg::Empty{});
        label_->setText("Waiting for simulation inputs");
        timer->stop();
      }
    });
    timer->start(100);
  }

private:
  QLabel * label_;
  QPushButton * start_button_;
  QPushButton * stop_button_;
  QPushButton * retry_button_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr ready_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr start_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr retry_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_;
};
}  // namespace spark_rviz_ready

PLUGINLIB_EXPORT_CLASS(spark_rviz_ready::ReadyPanel, rviz_common::Panel)
