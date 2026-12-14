#include <QCheckBox>
#include <QComboBox>
#include <QCompleter>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSet>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <array>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <std_msgs/msg/string.hpp>

namespace spark_rviz_ready
{
namespace
{
QString format_number(double value)
{
  return QString::number(value, 'g', 16);
}

constexpr std::array<const char *, 3> axes{"x", "y", "z"};

QJsonValue number(QLineEdit * field)
{
  bool ok = false;
  const double value = field->text().toDouble(&ok);
  return ok && std::isfinite(value) ? QJsonValue(value) : QJsonValue();
}

QJsonValue optional_number(QLineEdit * field)
{
  const auto value = number(field);
  return value.isDouble() || field->text().trimmed().isEmpty() ?
         value : QJsonValue(field->text());
}

QJsonValue tick(QLineEdit * field)
{
  const auto seconds = number(field);
  const double ticks = seconds.toDouble() * 10;
  if (!seconds.isDouble() || ticks < 0 || ticks > 1e9 ||
    std::abs(ticks - std::round(ticks)) > 1e-7)
  {
    return QJsonValue();
  }
  return QJsonValue(static_cast<int>(std::round(ticks)));
}

QJsonObject vector_values(const std::array<QLineEdit *, 3> & fields)
{
  return {{"x", number(fields[0])}, {"y", number(fields[1])}, {"z", number(fields[2])}};
}

void set_vector(
  const std::array<QLineEdit *, 3> & fields, const QJsonObject & values, int decimals = -1)
{
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const auto value = values.value(axes[i]).toDouble();
    fields[i]->setText(decimals < 0 ? format_number(value) : QString::number(value, 'f', decimals));
  }
}

void update_list(QListWidget * list, const QStringList & rows)
{
  bool same = list->count() == rows.size();
  for (int i = 0; same && i < rows.size(); ++i) {
    same = list->item(i)->text() == rows[i];
  }
  if (!same) {
    const auto previous = list->currentRow();
    const QSignalBlocker block(list);
    list->clear();
    list->addItems(rows);
    if (previous >= 0 && previous < list->count()) {
      list->setCurrentRow(previous);
    }
  }
}
}  // namespace

class ScenarioEditorPanel : public rviz_common::Panel
{
public:
  explicit ScenarioEditorPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * layout = new QVBoxLayout(this);
    auto * files = new QHBoxLayout();
    layout->addLayout(files);
    button(files, "Open Scenario…", [this]() {
      if (!confirm_discard()) {
        return;
      }
      const auto path = QFileDialog::getOpenFileName(
        this, "Open scenario", "/home/spark", "Scenario YAML (*.yaml *.yml)");
      if (!path.isEmpty()) {
        send({{"action", "open"}, {"path", path}});
      }
    });
    button(files, "New Draft", [this]() {
      if (confirm_discard()) {
        send({{"action", "new"}});
      }
    });
    source_ = new QLabel(this);
    source_->setWordWrap(true);
    layout->addWidget(source_);
    tabs_ = new QTabWidget(this);
    layout->addWidget(tabs_);
    build_start();
    build_goals();
    build_objects();
    build_events();
    build_world();
    build_run();
    auto * actions = new QHBoxLayout();
    layout->addLayout(actions);
    button(actions, "Reset Draft", [this]() {
      if (confirm_discard()) {
        send({{"action", "reset"}});
      }
    });
    check_ = button(actions, "Check with Planner", [this]() {
      send({{"action", "check"}, {"settings", settings_request()}});
    });
    auto * save = new QHBoxLayout();
    layout->addLayout(save);
    button(save, "Save Copy", [this]() {
      send({{"action", "save"}, {"overwrite", false}, {"settings", settings_request()}});
    });
    overwrite_ = button(save, "Save Changes", [this]() {
      if (QMessageBox::question(this, "Save changes", "Replace the opened output scenario?") ==
        QMessageBox::Yes)
      {
        send({{"action", "save"}, {"overwrite", true}, {"settings", settings_request()}});
      }
    });
    overwrite_->setEnabled(false);
    check_->setEnabled(false);
    warning_ = new QLabel(this);
    warning_->setWordWrap(true);
    layout->addWidget(warning_);
    status_ = new QLabel("Waiting for the Scenario Editor", this);
    status_->setWordWrap(true);
    status_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(status_);
  }

  void onInitialize() override
  {
    auto * context = getDisplayContext();
    auto node = context->getRosNodeAbstraction().lock()->get_raw_node();
    commands_ = node->create_publisher<std_msgs::msg::String>("command", 10);
    state_ = node->create_subscription<std_msgs::msg::String>(
      "state", rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String & msg) {
        QMetaObject::invokeMethod(this, [this, data = QByteArray::fromStdString(msg.data)]() {
          update(QJsonDocument::fromJson(data).object());
        }, Qt::QueuedConnection);
      });
    const auto initial_frame = context->getFrameCount();
    auto * layout_timer = new QTimer(this);
    connect(layout_timer, &QTimer::timeout, this, [this, context, initial_frame, layout_timer]() {
      if (context->getFrameCount() <= initial_frame || !window()->isVisible()) {
        return;
      }
      apply_startup_layout();
      layout_timer->stop();
    });
    layout_timer->start(100);
  }

private:
  void apply_startup_layout()
  {
    auto * frame = qobject_cast<QMainWindow *>(window());
    if (!frame || !frame->centralWidget()) {
      return;
    }
    for (auto * parent = parentWidget(); parent; parent = parent->parentWidget()) {
      if (auto * dock = qobject_cast<QDockWidget *>(parent)) {
        frame->addDockWidget(Qt::RightDockWidgetArea, dock);
        break;
      }
    }
    for (const auto & name : {"Time", "Views"}) {
      if (auto * dock = frame->findChild<QDockWidget *>(name)) {
        dock->close();
      }
    }
    QToolButton * left_arrow = nullptr;
    for (auto * button : frame->centralWidget()->findChildren<QToolButton *>(
        QString(), Qt::FindDirectChildrenOnly))
    {
      if (button->isCheckable() &&
        (button->arrowType() == Qt::LeftArrow || button->arrowType() == Qt::RightArrow) &&
        (!left_arrow || button->x() < left_arrow->x()))
      {
        left_arrow = button;
      }
    }
    if (left_arrow) {
      // Reapply the collapse now that the docks have been shown.
      left_arrow->setChecked(false);
      left_arrow->setChecked(true);
    }
  }

  template<typename Callback>
  QPushButton * button(QBoxLayout * layout, const QString & text, Callback callback)
  {
    auto * result = new QPushButton(text, this);
    connect(result, &QPushButton::clicked, this, callback);
    layout->addWidget(result);
    return result;
  }

  bool confirm_discard()
  {
    return QMessageBox::question(this, "Discard draft edits", "Discard any unsaved draft edits?") ==
           QMessageBox::Yes;
  }

  void send(const QJsonObject & request)
  {
    if (commands_ && commands_->get_subscription_count()) {
      std_msgs::msg::String message;
      message.data = QJsonDocument(request).toJson(QJsonDocument::Compact).toStdString();
      commands_->publish(message);
    } else {
      status_->setText("Waiting for the Scenario Editor");
    }
  }

  QJsonObject settings_request() const
  {
    return {{"action", "settings"}, {"name", name_->text()},
      {"duration", number(duration_)}, {"replanning", replanning_->isChecked()},
      {"simulator", simulator_->currentData().toString()},
      {"path_follower", follower_->currentData().toString()},
      {"smoothness", smoothness_->isEnabled() ? optional_number(smoothness_) : QJsonValue()},
      {"manipulation_graph", write_back_->isChecked() ? "write_back" : "unchanged"}};
  }

  void build_run()
  {
    auto * tab = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(tab);
    auto * form = new QFormLayout();
    name_ = new QLineEdit(tab);
    duration_ = new QLineEdit(tab);
    simulator_ = new QComboBox(tab);
    simulator_->addItem("Minimalist", "minimalist");
    simulator_->addItem("Gazebo physics", "physics");
    follower_ = new QComboBox(tab);
    follower_->addItem("Waypoint", "waypoint");
    follower_->addItem("Bézier", "bezier");
    follower_->addItem("B-spline", "bspline");
    smoothness_ = new QLineEdit(tab);
    smoothness_->setPlaceholderText("Default 0.5");
    smoothness_->setEnabled(false);
    connect(follower_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) {
      smoothness_->setEnabled(index > 0);
    });
    write_back_ = new QCheckBox("Write manipulation results to the graph", tab);
    replanning_ = new QCheckBox("Enable replanning", tab);
    form->addRow("Scenario name", name_);
    form->addRow("Duration (s)", duration_);
    form->addRow("Simulator", simulator_);
    form->addRow("Path follower", follower_);
    form->addRow("Smoothness (0–1)", smoothness_);
    form->addRow(replanning_);
    form->addRow(write_back_);
    layout->addLayout(form);
    auto * buttons = new QHBoxLayout();
    button(buttons, "Apply Settings", [this]() {send(settings_request());});
    layout->addLayout(buttons);
    layout->addStretch();
    tabs_->addTab(tab, "Run");
  }

  void build_start()
  {
    auto * tab = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(tab);
    auto * guide = new QLabel(
      "Use 2D Pose Estimate in the RViz toolbar. Click a location and drag to set the heading.",
      tab);
    guide->setWordWrap(true);
    layout->addWidget(guide);
    auto * form = new QFormLayout();
    const std::array<const char *, 3> labels{"X (m)", "Y (m)", "Yaw (rad)"};
    for (std::size_t i = 0; i < pose_.size(); ++i) {
      pose_[i] = new QLineEdit(tab);
      form->addRow(labels[i], pose_[i]);
    }
    layout->addLayout(form);
    auto * buttons = new QHBoxLayout();
    layout->addLayout(buttons);
    auto apply = [this](bool snap) {
        send({{"action", "pose"}, {"x", number(pose_[0])}, {"y", number(pose_[1])},
          {"yaw", number(pose_[2])}, {"snap", snap}});
      };
    button(buttons, "Apply Pose", [apply]() {apply(false);});
    button(buttons, "Snap to Waypoint", [apply]() {apply(true);});
    button(buttons, "Pick Start Waypoint", [this]() {
      send({{"action", "mode"}, {"mode", "start"}});
    });
    layout->addStretch();
    tabs_->addTab(tab, "Start");
  }

  void build_goals()
  {
    auto * tab = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(tab);
    goal_message_ = new QLabel(tab);
    goal_message_->setWordWrap(true);
    layout->addWidget(goal_message_);
    goal_tools_ = new QWidget(tab);
    auto * tools = new QVBoxLayout(goal_tools_);
    tools->setContentsMargins(0, 0, 0, 0);
    auto * form = new QFormLayout();
    tools->addLayout(form);
    predicate_ = new QComboBox(tab);
    predicate_->addItem("Finish at place", "at-place");
    predicate_->addItem("Finish at object", "at-object");
    predicate_->addItem("Finish in region", "in-region");
    predicate_->addItem("Visit place", "visited-place");
    predicate_->addItem("Visit object", "visited-object");
    predicate_->addItem("Visit region", "visited-region");
    predicate_->addItem("Move object to place", "object-in-place");
    predicate_->addItem("Inspect flagged object", "suspicious");
    predicate_->addItem("Hold object", "holding");
    predicate_->addItem("Gripper is occupied", "hand-full");
    form->addRow("Predicate", predicate_);
    for (std::size_t i = 0; i < target_.size(); ++i) {
      target_[i] = new QComboBox(tab);
      target_[i]->setEditable(true);
      target_[i]->setInsertPolicy(QComboBox::NoInsert);
      connect(target_[i], qOverload<int>(&QComboBox::activated), this, [this, i](int) {
        send({{"action", "select"}, {"kind", kinds()[i]}, {"name", target_[i]->currentText()}});
      });
      pick_[i] = new QPushButton("Pick in View", tab);
      connect(pick_[i], &QPushButton::clicked, this, [this, i]() {
        active_target_ = static_cast<int>(i);
        const auto mode = predicate_->currentData().toString() == "suspicious" ?
          QString("inspection") : kinds()[i];
        send({{"action", "mode"}, {"mode", mode}});
      });
      auto * row = new QHBoxLayout();
      row->addWidget(target_[i], 1);
      row->addWidget(pick_[i]);
      form->addRow(i == 0 ? "Target" : "Place", row);
    }
    negate_ = new QCheckBox("Negate", tab);
    form->addRow(negate_);
    effect_ = new QLabel(tab);
    effect_->setWordWrap(true);
    tools->addWidget(effect_);
    auto * buttons = new QHBoxLayout();
    tools->addLayout(buttons);
    button(buttons, "Add Clause", [this]() {
      QString clause = "(" + predicate_->currentData().toString();
      const auto types = kinds();
      for (std::size_t i = 0; i < types.size(); ++i) {
        if (!types[i].isEmpty()) {
          clause += " " + target_[i]->currentText().trimmed();
        }
      }
      clause += ")";
      if (predicate_->currentData().toString() == "suspicious" || negate_->isChecked()) {
        clause = "(not " + clause + ")";
      }
      send({{"action", "add_clause"}, {"clause", clause}});
    });
    button(buttons, "Remove Clause", [this]() {
      send({{"action", "remove_clause"}, {"index", clauses_->currentRow()}});
    });
    layout->addWidget(goal_tools_);
    clauses_ = new QListWidget(tab);
    clauses_->setMaximumHeight(115);
    layout->addWidget(clauses_);
    goal_ = new QPlainTextEdit(tab);
    goal_->setReadOnly(true);
    goal_->setMaximumHeight(95);
    layout->addWidget(goal_);
    plan_preview_ = new QPlainTextEdit(tab);
    plan_preview_->setReadOnly(true);
    plan_preview_->setMaximumHeight(110);
    plan_preview_->hide();
    layout->addWidget(plan_preview_);
    layout->addStretch();
    connect(predicate_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
      negate_->setChecked(false);
      negate_->setVisible(predicate_->currentData().toString() != "suspicious");
      refresh_targets();
    });
    connect(negate_, &QCheckBox::toggled, this, [this](bool) {update_effect();});
    refresh_targets();
    tabs_->addTab(tab, "Goals");
  }

  std::array<QString, 2> kinds() const
  {
    const auto predicate = predicate_->currentData().toString();
    if (predicate == "object-in-place") {
      return {"object", "place"};
    }
    if (predicate.contains("object") || predicate == "suspicious" || predicate == "holding") {
      return {"object", ""};
    }
    if (predicate.contains("region")) {
      return {"region", ""};
    }
    return {predicate == "hand-full" ? "" : "place", ""};
  }

  void update_effect()
  {
    const auto predicate = predicate_->currentData().toString();
    const auto negative = negate_->isChecked();
    QString effect;
    if (predicate == "suspicious") {
      effect = "Inspect a flagged object to clear its suspicion.";
    } else if (predicate.startsWith("visited-")) {
      effect = negative ? "Exclude the target waypoints from the route." :
        "Require a visit. The planner chooses the order.";
    } else if (predicate == "object-in-place") {
      effect = negative ? "The object must be absent from this place at the end." :
        "The object must end at this place.";
    } else if (predicate.startsWith("at-") || predicate == "in-region") {
      effect = negative ? "Finish outside this target. Passing through is allowed." :
        "Choose one robot finish condition.";
    }
    effect_->setText(effect);
    effect_->setVisible(!effect.isEmpty());
  }

  void refresh_targets()
  {
    const auto types = kinds();
    for (std::size_t i = 0; i < types.size(); ++i) {
      const auto previous = target_[i]->currentText();
      const QSignalBlocker block(target_[i]);
      target_[i]->clear();
      target_[i]->setEnabled(!types[i].isEmpty());
      pick_[i]->setEnabled(!types[i].isEmpty());
      const auto symbols = i == 0 && predicate_->currentData().toString() == "suspicious" ?
        inspectable_ : symbols_.value(types[i]).toArray();
      QStringList ids;
      for (const auto & value : symbols) {
        ids.append(value.toString());
      }
      target_[i]->addItems(ids);
      if (ids.contains(previous)) {
        target_[i]->setCurrentText(previous);
      } else {
        target_[i]->setCurrentIndex(-1);
      }
    }
    update_effect();
  }

  void build_objects()
  {
    objects_tab_ = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(objects_tab_);
    auto * form = new QFormLayout();
    object_ = new QComboBox(objects_tab_);
    object_->setEditable(true);
    object_->setInsertPolicy(QComboBox::NoInsert);
    object_->completer()->setCompletionMode(QCompleter::PopupCompletion);
    object_->completer()->setFilterMode(Qt::MatchContains);
    connect(object_, qOverload<int>(&QComboBox::activated), this, [this](int) {
      show_object();
      send({{"action", "select"}, {"kind", "object"}, {"name", object_->currentData().toString()}});
    });
    auto * selection = new QHBoxLayout();
    selection->addWidget(object_, 1);
    button(selection, "Pick in View", [this]() {send({{"action", "mode"}, {"mode", "object"}});});
    form->addRow("Object", selection);
    object_status_ = new QLabel(objects_tab_);
    object_status_->setWordWrap(true);
    form->addRow(object_status_);
    position_tools_ = new QWidget(objects_tab_);
    auto * position_form = new QFormLayout(position_tools_);
    position_form->setContentsMargins(0, 0, 0, 0);
    position_form->addRow("Starting XYZ (m)", triplet(position_tools_, object_position_));
    auto * position_buttons = new QHBoxLayout();
    button(position_buttons, "Pick Position in View", [this]() {
      send({{"action", "mode"}, {"mode", "object_position"},
        {"name", object_->currentData().toString()}});
    });
    button(position_buttons, "Apply Position", [this]() {
      send({{"action", "object_position"}, {"name", object_->currentData().toString()},
        {"position", vector_values(object_position_)}});
    });
    button(position_buttons, "Clear Override", [this]() {
      send({{"action", "object_position"}, {"name", object_->currentData().toString()},
        {"position", QJsonValue()}});
    });
    position_form->addRow(position_buttons);
    form->addRow(position_tools_);
    layout->addLayout(form);

    rule_tools_ = new QWidget(objects_tab_);
    auto * rule_form = new QFormLayout(rule_tools_);
    rule_form->setContentsMargins(0, 0, 0, 0);
    rule_type_ = new QComboBox(rule_tools_);
    rule_type_->addItem("Label", "label");
    rule_type_->addItem("Object symbol", "symbol");
    rule_match_ = new QComboBox(rule_tools_);
    rule_match_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    suspicious_ = new QComboBox(rule_tools_);
    manipulable_ = new QComboBox(rule_tools_);
    for (auto * field : {suspicious_, manipulable_}) {
      field->addItem("Inherit");
      field->addItem("Yes", true);
      field->addItem("No", false);
    }
    rule_form->addRow("Rule applies to", rule_type_);
    rule_form->addRow("Match", rule_match_);
    rule_form->addRow("Suspicious", suspicious_);
    rule_form->addRow("Manipulable", manipulable_);
    auto * rule_buttons = new QHBoxLayout();
    auto send_rule = [this](const QJsonObject & flags) {
        send({{"action", "interaction_rule"}, {"type", rule_type_->currentData().toString()},
          {"match", rule_match_->currentText()}, {"flags", flags}});
      };
    button(rule_buttons, "Apply Rule", [this, send_rule]() {
      QJsonObject flags;
      const auto suspicious = QJsonValue::fromVariant(suspicious_->currentData());
      const auto manipulable = QJsonValue::fromVariant(manipulable_->currentData());
      if (suspicious.isBool()) {
        flags.insert("suspicious", suspicious);
      }
      if (manipulable.isBool()) {
        flags.insert("manipulable", manipulable);
      }
      send_rule(flags);
    });
    button(rule_buttons, "Clear Rule", [send_rule]() {send_rule({});});
    rule_form->addRow(rule_buttons);
    layout->addWidget(rule_tools_);
    connect(rule_type_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
      refresh_rule_matches();
    });
    connect(rule_match_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
      show_rule();
    });
    layout->addStretch();
    show_object();
    tabs_->addTab(objects_tab_, "Objects");
  }

  void show_object()
  {
    const auto object = objects_.value(object_->currentData().toString()).toObject();
    const bool present = !object.isEmpty();
    position_tools_->setEnabled(present);
    if (present) {
      set_vector(object_position_, object.value("position").toObject());
    } else {
      for (auto * field : object_position_) {
        field->clear();
      }
    }
    show_object_flags();
  }

  void show_object_flags()
  {
    const auto object = objects_.value(object_->currentData().toString()).toObject();
    object_status_->setText(object.isEmpty() || rule_tools_->isHidden() ? QString() :
      QString("Suspicious: %1 · Manipulable: %2")
      .arg(object.value("suspicious").toBool() ? "yes" : "no",
        object.value("manipulable").toBool() ? "yes" : "no"));
  }

  void show_rule()
  {
    QJsonObject flags;
    for (const auto & value : interaction_rules_) {
      const auto rule = value.toObject();
      if (rule.value("type").toString() == rule_type_->currentData().toString() &&
        rule.value("match").toString() == rule_match_->currentText())
      {
        flags = rule.value("flags").toObject();
        break;
      }
    }
    const auto suspicious = flags.value("suspicious");
    const auto manipulable = flags.value("manipulable");
    suspicious_->setCurrentIndex(suspicious.isBool() ? suspicious_->findData(suspicious.toBool()) : 0);
    manipulable_->setCurrentIndex(manipulable.isBool() ? manipulable_->findData(manipulable.toBool()) : 0);
  }

  void refresh_rule_matches()
  {
    const auto previous = rule_match_->currentText();
    const QSignalBlocker block(rule_match_);
    rule_match_->clear();
    if (rule_type_->currentData().toString() == "label") {
      for (const auto & value : labels_) {
        rule_match_->addItem(value.toString());
      }
    } else {
      rule_match_->addItems(objects_.keys());
    }
    const auto current = objects_.value(object_->currentData().toString()).toObject();
    const auto match = rule_type_->currentData().toString() == "label" ?
      current.value("label").toString() : object_->currentData().toString();
    const auto index = rule_match_->findText(previous);
    const auto object_index = rule_match_->findText(match);
    rule_match_->setCurrentIndex(index >= 0 ? index : (object_index >= 0 ? object_index : 0));
    show_rule();
  }

  void build_world()
  {
    auto * tab = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(tab);
    auto * form = new QFormLayout();
    world_mode_ = new QComboBox(tab);
    world_mode_->addItem("World YAML", "file");
    world_mode_->addItem("Mesh-aware generation", "mesh_aware");
    world_mode_->addItem("Legacy generation", "legacy");
    form->addRow("Source", world_mode_);
    world_path_ = new QLineEdit(tab);
    auto * path = new QHBoxLayout();
    path->addWidget(world_path_, 1);
    world_browse_ = button(path, "Browse…", [this]() {
      const auto file = QFileDialog::getOpenFileName(
        this, "Open world", "/home/spark/data/worlds", "World YAML (*.yaml *.yml)");
      if (!file.isEmpty()) {
        world_path_->setText(file);
      }
    });
    form->addRow("World YAML", path);
    world_radius_ = new QLineEdit(tab);
    form->addRow("Footprint radius (m)", world_radius_);
    layout->addLayout(form);
    connect(world_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
      update_world_fields();
    });
    auto * buttons = new QHBoxLayout();
    button(buttons, "Apply World", [this]() {
      send({{"action", "world"}, {"source", world_mode_->currentData().toString()},
        {"path", world_path_->text().trimmed()}, {"radius", optional_number(world_radius_)}});
    });
    layout->addLayout(buttons);
    world_info_ = new QLabel(tab);
    world_info_->setWordWrap(true);
    layout->addWidget(world_info_);
    layout->addStretch();
    update_world_fields();
    tabs_->addTab(tab, "World");
  }

  void update_world_fields()
  {
    const bool file = world_mode_->currentData().toString() == "file";
    world_path_->setEnabled(file);
    world_browse_->setEnabled(file);
    world_radius_->setEnabled(!file);
  }

  void build_events()
  {
    auto * tab = new QWidget(tabs_);
    auto * layout = new QVBoxLayout(tab);
    event_list_ = new QListWidget(tab);
    event_list_->setMaximumHeight(95);
    auto * edit = new QFormLayout();
    layout->addLayout(edit);
    type_ = new QComboBox(tab);
    type_->addItem("Add obstacle", "add_obstacle");
    type_->addItem("Remove obstacle", "remove_obstacle");
    time_ = new QLineEdit(tab);
    obstacle_ = new QLineEdit(tab);
    expansion_ = new QLineEdit(tab);
    edit->addRow("Type", type_);
    edit->addRow("Time (s, increments of 0.1)", time_);
    edit->addRow("Obstacle ID", obstacle_);
    edit->addRow("Center XYZ (m)", triplet(tab, center_));
    edit->addRow("Size XYZ (m)", triplet(tab, size_));
    edit->addRow("Clearance (m)", expansion_);
    auto * buttons = new QHBoxLayout();
    layout->addLayout(buttons);
    pick_center_ = button(buttons, "Pick Center in View", [this]() {
      send({{"action", "mode"}, {"mode", "obstacle"}});
    });
    button(buttons, "Apply Event", [this]() {
      preview_timer_->stop();
      send({{"action", "set_event"}, {"index", event_list_->currentRow()}, {"event", event_request()}});
    });
    button(buttons, "New Event", [this]() {
      event_list_->setCurrentRow(-1);
      clear_event();
      send({{"action", "clear_candidate"}});
      preview_timer_->start();
    });
    button(buttons, "Delete Event", [this]() {
      preview_timer_->stop();
      send({{"action", "remove_event"}, {"index", event_list_->currentRow()}});
    });
    blocked_ = new QLabel(tab);
    layout->addWidget(blocked_);
    layout->addWidget(event_list_);
    layout->addStretch();
    connect(event_list_, &QListWidget::currentRowChanged, this, [this](int index) {
      if (index >= 0) {
        show_event(events_.at(index).toObject());
        if (type_->currentIndex() == 0) {
          preview_timer_->start();
        } else {
          send({{"action", "clear_candidate"}, {"index", index}});
        }
      }
    });
    connect(type_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
      const auto kind = type_->currentData().toString();
      const bool box = kind == "add_obstacle";
      set_box_controls(box);
      if (box) {
        preview_timer_->start();
      } else {
        preview_timer_->stop();
        send({{"action", "clear_candidate"}});
      }
    });
    preview_timer_ = new QTimer(this);
    preview_timer_->setSingleShot(true);
    preview_timer_->setInterval(150);
    connect(preview_timer_, &QTimer::timeout, this, [this, tab]() {
      if (previous_.isEmpty() || tabs_->currentWidget() != tab || type_->currentIndex() != 0) {
        return;
      }
      const auto event = event_request();
      if (event.value("tick").toInt() < 1 || event.value("expansion_m").toDouble(-1) < 0 ||
        event.value("obstacle_id").toString().isEmpty())
      {
        return;
      }
      for (const auto * axis : axes) {
        if (!event.value("center").toObject().value(axis).isDouble() ||
          event.value("size").toObject().value(axis).toDouble() <= 0)
        {
          return;
        }
      }
      send({{"action", "preview_event"}, {"index", event_list_->currentRow()}, {"event", event}});
    });
    auto watch = [this](QLineEdit * field) {
        connect(field, &QLineEdit::textEdited, this, [this]() {preview_timer_->start();});
      };
    for (auto * field : {time_, obstacle_, expansion_}) {
      watch(field);
    }
    for (std::size_t i = 0; i < center_.size(); ++i) {
      watch(center_[i]);
      watch(size_[i]);
    }
    connect(tabs_, &QTabWidget::currentChanged, this, [this, tab](int index) {
      preview_timer_->stop();
      send({{"action", "active_tab"}, {"tab", tabs_->tabText(index).toLower()}});
      if (tabs_->currentWidget() == tab) {
        preview_timer_->start();
      }
    });
    clear_event();
    tabs_->addTab(tab, "Events");
  }

  void set_box_controls(bool enabled)
  {
    for (std::size_t i = 0; i < center_.size(); ++i) {
      center_[i]->setEnabled(enabled);
      size_[i]->setEnabled(enabled);
    }
    expansion_->setEnabled(enabled);
    pick_center_->setEnabled(enabled);
  }

  QJsonObject event_request() const
  {
    const auto kind = type_->currentData().toString();
    QJsonObject event{{"type", kind}, {"tick", tick(time_)}, {"obstacle_id", obstacle_->text()}};
    if (kind == "add_obstacle") {
      event.insert("center", vector_values(center_));
      event.insert("size", vector_values(size_));
      event.insert("expansion_m", number(expansion_));
    }
    return event;
  }

  QHBoxLayout * triplet(QWidget * parent, std::array<QLineEdit *, 3> & fields)
  {
    auto * result = new QHBoxLayout();
    for (std::size_t i = 0; i < fields.size(); ++i) {
      fields[i] = new QLineEdit(parent);
      fields[i]->setPlaceholderText(axes[i]);
      fields[i]->setMinimumWidth(35);
      result->addWidget(fields[i]);
    }
    return result;
  }

  void clear_event()
  {
    const QSignalBlocker block(type_);
    type_->setCurrentIndex(0);
    set_box_controls(true);
    time_->setText("2.5");
    QSet<QString> ids;
    for (const auto & event : events_) {
      ids.insert(event.toObject().value("obstacle_id").toString());
    }
    int suffix = 1;
    while (ids.contains(QString("obstacle_%1").arg(suffix))) {
      ++suffix;
    }
    obstacle_->setText(QString("obstacle_%1").arg(suffix));
    set_vector(center_, {{"x", start_x_}, {"y", start_y_}, {"z", start_z_ + 0.5}}, 3);
    set_vector(size_, {{"x", 1}, {"y", 1}, {"z", 1}});
    expansion_->setText(format_number(default_clearance_));
  }

  void show_event(const QJsonObject & event)
  {
    const QSignalBlocker block(type_);
    type_->setCurrentIndex(type_->findData(event.value("type").toString()));
    set_box_controls(type_->currentIndex() == 0);
    time_->setText(format_number(event.value("tick").toInt() / 10.0));
    obstacle_->setText(event.value("obstacle_id").toString());
    if (event.contains("center")) {
      set_vector(center_, event.value("center").toObject());
      set_vector(size_, event.value("size").toObject());
      expansion_->setText(format_number(event.value("expansion_m").toDouble(default_clearance_)));
    }
  }

  void update_run(const QJsonObject & state, bool reset)
  {
    if (reset || state.value("name") != previous_.value("name")) {
      name_->setText(state.value("name").toString());
    }
    if (reset || state.value("duration") != previous_.value("duration")) {
      duration_->setText(format_number(state.value("duration").toDouble()));
    }
    if (reset || state.value("replanning") != previous_.value("replanning")) {
      replanning_->setChecked(state.value("replanning").toBool());
    }
    if (reset || state.value("simulator") != previous_.value("simulator")) {
      simulator_->setCurrentIndex(simulator_->findData(state.value("simulator").toString()));
    }
    if (reset || state.value("path_follower") != previous_.value("path_follower")) {
      follower_->setCurrentIndex(follower_->findData(state.value("path_follower").toString()));
    }
    if (reset || state.value("smoothness") != previous_.value("smoothness")) {
      const auto smoothness = state.value("smoothness");
      smoothness_->setText(smoothness.isDouble() ? format_number(smoothness.toDouble()) : QString());
    }
    if (reset || state.value("manipulation_graph") != previous_.value("manipulation_graph")) {
      write_back_->setChecked(state.value("manipulation_graph").toString() == "write_back");
    }
    const bool planning = state.value("can_replan").toBool();
    replanning_->setEnabled(planning);
    write_back_->setEnabled(planning);
  }

  void update_objects(const QJsonObject & state, bool reset, const QString & status)
  {
    const auto old_id = object_->currentData().toString();
    const auto old_position = objects_.value(old_id).toObject().value("position");
    const auto objects = state.value("objects").toObject();
    const bool catalog_changed = reset || objects.keys() != objects_.keys();
    objects_ = objects;
    if (catalog_changed) {
      const QSignalBlocker block(object_);
      object_->clear();
      for (auto item = objects_.constBegin(); item != objects_.constEnd(); ++item) {
        const auto label = item.value().toObject().value("label").toString();
        object_->addItem(label.isEmpty() ? item.key() : label + " [" + item.key() + "]", item.key());
      }
      object_->setCurrentIndex(reset ? -1 : object_->findData(old_id));
    }
    const auto selected = state.value("selection").toArray();
    if (tabs_->currentWidget() == objects_tab_ && selected.size() == 2 &&
      selected.at(0).toString() == "object" && status.startsWith("Selected "))
    {
      const QSignalBlocker block(object_);
      object_->setCurrentIndex(object_->findData(selected.at(1).toString()));
    }
    const auto labels = state.value("labels").toArray();
    const bool matches_changed = catalog_changed || labels != labels_;
    const auto rules = state.value("interaction_rules").toArray();
    const bool rules_changed = rules != interaction_rules_;
    labels_ = labels;
    interaction_rules_ = rules;
    rule_tools_->setVisible(state.value("can_replan").toBool() || state.value("chat").toBool());
    const auto id = object_->currentData().toString();
    if (matches_changed) {
      refresh_rule_matches();
    } else if (old_id != id && !id.isEmpty()) {
      const auto match = rule_type_->currentData().toString() == "label" ?
        objects_.value(id).toObject().value("label").toString() : id;
      const auto index = rule_match_->findText(match);
      if (index >= 0) {
        rule_match_->setCurrentIndex(index);
      }
    } else if (rules_changed || status == "Object interaction rule updated") {
      show_rule();
    }
    if (catalog_changed || old_id != id || status == "Object position updated" ||
      old_position != objects_.value(id).toObject().value("position"))
    {
      show_object();
    } else {
      show_object_flags();
    }
    const auto picked = state.value("object_point").toArray();
    if (picked.size() == 3 && status.startsWith("Object position picked")) {
      set_vector(object_position_, {{"x", picked.at(0)}, {"y", picked.at(1)}, {"z", picked.at(2)}});
    }
  }

  void update_world(const QJsonObject & state, bool reset, const QString & status)
  {
    const auto path = state.value("world_path").toString();
    const auto generation = state.value("world_generation").toObject();
    if (reset || status.startsWith("World applied") ||
      state.value("world_path") != previous_.value("world_path") ||
      state.value("world_generation") != previous_.value("world_generation"))
    {
      const auto mode = path.isEmpty() ? generation.value("mode").toString("mesh_aware") :
        QString("file");
      world_mode_->setCurrentIndex(world_mode_->findData(mode));
      world_path_->setText(path);
      const auto radius = generation.value("footprint_radius_m");
      world_radius_->setText(radius.isDouble() ? format_number(radius.toDouble()) : QString());
    }
    const auto info = state.value("world_info").toObject();
    world_radius_->setPlaceholderText("Default");
    world_info_->setText(QString("%1 waypoints · %2 edges · %3 m footprint radius\n%4")
      .arg(info.value("waypoints").toInt()).arg(info.value("edges").toInt())
      .arg(format_number(info.value("radius").toDouble()))
      .arg(info.value("source").toString()));
  }

  void update(const QJsonObject & state)
  {
    if (state.isEmpty()) {
      return;
    }
    const bool new_scene = state.value("generation") != previous_.value("generation");
    const auto status = state.value("status").toString();
    const bool reset = new_scene || status == "Restored the last saved draft";
    const auto pose = state.value("pose").toObject();
    start_x_ = pose.value("x").toDouble();
    start_y_ = pose.value("y").toDouble();
    start_z_ = state.value("elevation").toDouble();
    default_clearance_ = state.value("default_clearance").toDouble();
    if (new_scene && !previous_.isEmpty()) {
      auto * context = getDisplayContext();
      context->getRootDisplayGroup()->reset();
      if (auto * view = context->getViewManager()->getCurrent()) {
        view->lookAt(pose.value("x").toDouble(), pose.value("y").toDouble(),
          state.value("elevation").toDouble());
      }
      send({{"action", "refresh"}});
    }
    if (reset || pose != previous_.value("pose").toObject() || status.startsWith("Start pose")) {
      for (std::size_t i = 0; i < pose_.size(); ++i) {
        const std::array<const char *, 3> keys{"x", "y", "yaw"};
        pose_[i]->setText(format_number(pose.value(keys[i]).toDouble()));
      }
    }
    update_run(state, reset);
    update_objects(state, reset, status);
    update_world(state, reset, status);
    check_->setEnabled(state.value("planner_check").toBool());
    overwrite_->setEnabled(state.value("can_overwrite").toBool());

    const auto scene = state.value("graph").toString();
    const auto path = state.value("source").toString();
    source_->setText(QFileInfo(path.isEmpty() ? scene : path).fileName());
    source_->setToolTip(path.isEmpty() ? scene : path);
    const auto editable = state.value("editable_goal").toBool();
    goal_tools_->setVisible(editable);
    clauses_->setVisible(editable);
    goal_->setVisible(!state.value("goal").toString().isEmpty());
    const auto scripted = state.value("scripted").toString();
    goal_message_->setVisible(!editable);
    if (state.value("chat").toBool()) {
      goal_message_->setText("Enter the goal when you run make chat.");
    } else if (!editable) {
      goal_message_->setText(scripted.isEmpty() ? "This PDDL expression is preserved as written." :
        "Scripted actions: " + scripted + "\nEdit the referenced action file to change the sequence.");
    }
    if (reset || state.value("symbols").toObject() != symbols_ ||
      state.value("inspectable").toArray() != inspectable_)
    {
      symbols_ = state.value("symbols").toObject();
      inspectable_ = state.value("inspectable").toArray();
      refresh_targets();
    }
    const auto selected = state.value("selection").toArray();
    if (tabs_->tabText(tabs_->currentIndex()) == "Goals" && selected.size() == 2 &&
      status.startsWith("Selected "))
    {
      const auto types = kinds();
      for (int i : {active_target_, 1 - active_target_}) {
        const auto index = target_[i]->findText(selected.at(1).toString());
        if (types[i] == selected.at(0).toString() && index >= 0) {
          target_[i]->setCurrentIndex(index);
          break;
        }
      }
    }
    QStringList clauses;
    for (const auto & value : state.value("clauses").toArray()) {
      clauses.append(value.toString());
    }
    update_list(clauses_, clauses);
    if (state.value("goal") != previous_.value("goal")) {
      goal_->setPlainText(state.value("goal").toString());
    }
    if (state.value("plan_actions") != previous_.value("plan_actions")) {
      QStringList actions;
      for (const auto & value : state.value("plan_actions").toArray()) {
        actions.append(value.toString());
      }
      plan_preview_->setPlainText(actions.join("\n"));
      plan_preview_->setVisible(!actions.isEmpty());
    }

    const auto new_events = state.value("events").toArray();
    if (reset || new_events != events_) {
      events_ = new_events;
      QStringList rows;
      for (const auto & value : events_) {
        const auto event = value.toObject();
        auto detail = event.value("obstacle_id").toString();
        rows.append(format_number(event.value("tick").toInt() / 10.0) + " s  " +
          event.value("type").toString().replace('_', ' ') + "  " + detail);
      }
      update_list(event_list_, rows);
      event_list_->setCurrentRow(-1);
      if (reset || status == "Events updated") {
        clear_event();
        if (reset) {
          preview_timer_->start();
        }
      }
    }
    const auto center = state.value("obstacle_center").toArray();
    if (center.size() == 3 && status.startsWith("Obstacle XY")) {
      preview_timer_->start();
      const auto half_height = number(size_[2]).toDouble(1.0) / 2;
      set_vector(center_, {{"x", center[0]}, {"y", center[1]}, {"z", center[2].toDouble() + half_height}}, 3);
    }
    if (status.startsWith("Obstacle center moved")) {
      set_vector(center_, state.value("event_center").toObject(), 3);
    }
    blocked_->setText(QString("%1 blocked edges at %2 s").arg(state.value("blocked").toInt()).arg(
      state.value("preview_tick").toInt() / 10.0));
    warning_->setText(state.value("warning").toString());
    warning_->setVisible(!warning_->text().isEmpty());
    status_->setText(status);
    previous_ = state;
  }

  QLabel * source_;
  QTabWidget * tabs_;
  std::array<QLineEdit *, 3> pose_;
  QLabel * goal_message_;
  QWidget * goal_tools_;
  QComboBox * predicate_;
  std::array<QComboBox *, 2> target_;
  std::array<QPushButton *, 2> pick_;
  int active_target_{0};
  QCheckBox * negate_;
  QLabel * effect_;
  QListWidget * clauses_;
  QPlainTextEdit * goal_;
  QPlainTextEdit * plan_preview_;
  QWidget * objects_tab_;
  QComboBox * object_;
  QLabel * object_status_;
  QWidget * position_tools_;
  std::array<QLineEdit *, 3> object_position_;
  QWidget * rule_tools_;
  QComboBox * rule_type_;
  QComboBox * rule_match_;
  QComboBox * suspicious_;
  QComboBox * manipulable_;
  QComboBox * world_mode_;
  QLineEdit * world_path_;
  QPushButton * world_browse_;
  QLineEdit * world_radius_;
  QLabel * world_info_;
  QListWidget * event_list_;
  QComboBox * type_;
  QLineEdit * time_;
  QLineEdit * obstacle_;
  std::array<QLineEdit *, 3> center_;
  std::array<QLineEdit *, 3> size_;
  QLineEdit * expansion_;
  QPushButton * pick_center_;
  QTimer * preview_timer_;
  double start_x_{0}, start_y_{0}, start_z_{0}, default_clearance_{0};
  QLabel * blocked_;
  QLineEdit * name_;
  QLineEdit * duration_;
  QCheckBox * replanning_;
  QComboBox * simulator_;
  QComboBox * follower_;
  QLineEdit * smoothness_;
  QCheckBox * write_back_;
  QPushButton * check_;
  QPushButton * overwrite_;
  QLabel * warning_;
  QLabel * status_;
  QJsonObject symbols_;
  QJsonObject objects_;
  QJsonArray labels_;
  QJsonArray interaction_rules_;
  QJsonArray inspectable_;
  QJsonArray events_;
  QJsonObject previous_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr commands_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_;
};
}  // namespace spark_rviz_ready

PLUGINLIB_EXPORT_CLASS(spark_rviz_ready::ScenarioEditorPanel, rviz_common::Panel)
