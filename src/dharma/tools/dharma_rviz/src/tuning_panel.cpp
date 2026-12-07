#include "dharma_rviz/tuning_panel.hpp"

#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QSaveFile>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include "dharma_rviz/common/params.hpp"
#include "dharma_rviz/common/yaml.hpp"
#include "dharma_rviz/tuning/param_yaml.hpp"

namespace dharma_rviz
{

TuningPanel::TuningPanel(QWidget * parent) : RosPanel("tuning", 380, parent)
{
  node_combo_ = new QComboBox;
  node_combo_->setObjectName("node");
  node_combo_->setEditable(true);
  refresh_button_ = new QPushButton("↻");
  refresh_button_->setToolTip("List the running nodes");
  load_button_ = new QPushButton("Load");
  auto * node_row = new QHBoxLayout;
  node_row->addWidget(node_combo_, 1);
  node_row->addWidget(refresh_button_);
  node_row->addWidget(load_button_);

  selector_rows_ = new QFormLayout;  // one combo box per implementation selector of the node

  live_check_ = new QCheckBox("Apply on change");
  live_check_->setChecked(false);  // edits are sent with Apply unless asked for
  show_all_check_ = new QCheckBox("Show all groups");
  auto * option_row = new QHBoxLayout;
  option_row->addWidget(live_check_);
  option_row->addWidget(show_all_check_);

  scroll_ = new QScrollArea;
  scroll_->setWidgetResizable(true);
  scroll_->setMinimumHeight(250);
  apply_button_ = new QPushButton("Apply");
  save_button_ = new QPushButton("Save YAML...");
  auto * action_row = new QHBoxLayout;
  action_row->addWidget(apply_button_);
  action_row->addWidget(save_button_);
  status_label_ = new QLabel("pick a node and press Load");
  status_label_->setWordWrap(true);

  auto * layout = new QVBoxLayout;
  layout->addLayout(node_row);
  layout->addLayout(selector_rows_);
  layout->addLayout(option_row);
  layout->addWidget(scroll_, 1);
  layout->addLayout(action_row);
  layout->addWidget(status_label_);
  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);
  main_layout->addWidget(makeGroup("Parameter Tuning", layout), 1);
  setLayout(main_layout);

  loader_ = new ParamLoader(this);

  connect(refresh_button_, &QPushButton::clicked, this, &TuningPanel::onRefreshNodes);
  connect(load_button_, &QPushButton::clicked, this, &TuningPanel::onLoad);
  connect(apply_button_, &QPushButton::clicked, this, &TuningPanel::onApply);
  connect(save_button_, &QPushButton::clicked, this, &TuningPanel::onSaveYaml);
  connect(show_all_check_, &QCheckBox::toggled, this, [this](bool) { render(); });
}

void TuningPanel::setupRos() { onRefreshNodes(); }

void TuningPanel::onTick()
{
  if (node_combo_->count() == 0) {
    onRefreshNodes();
  }
}

void TuningPanel::onRefreshNodes()
{
  if (!node_) {
    return;
  }
  const QString current = node_combo_->currentText();
  node_combo_->clear();
  for (const auto & name : node_->get_node_names()) {
    if (name.rfind("/dharma_rviz_", 0) != 0 && name.rfind("/rviz", 0) != 0) {
      node_combo_->addItem(QString::fromStdString(name));
    }
  }
  node_combo_->setCurrentText(current);
}

void TuningPanel::onLoad()
{
  std::string target = node_combo_->currentText().trimmed().toStdString();
  if (target.empty() || !node_) {
    return;
  }
  target_ = target.front() == '/' ? target : "/" + target;
  ++generation_;  // set_parameters answers for an older target no longer touch the form
  // Drop the previous node's form first: Apply must never send its values to the new target.
  params_.clear();
  dirty_.clear();
  form_ = nullptr;
  scroll_->setWidget(new QWidget);  // deletes the previous form
  clearSelectors();
  client_ = std::make_shared<compat::ParametersClient>(node_, target_);
  setStatus(status_label_, "loading " + target_ + "...", Tone::Pending);
  loader_->load(
    client_, target_, [this](bool ok, const std::string & message, ParamLoader::Params params) {
      if (ok) {
        params_ = std::move(params);
        render();
      }
      setStatus(status_label_, message, ok ? Tone::Good : Tone::Warn);
    });
}

std::vector<std::string> TuningPanel::selectors() const
{
  std::vector<std::string> found;
  for (const auto & name : selectorNames()) {
    const auto it = params_.find(name);
    if (
      it != params_.end() &&
      it->second.value.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      found.push_back(name);
    }
  }
  return found;
}

void TuningPanel::clearSelectors()
{
  // deleteLater: the combo box whose choice was sent may still be in its activated signal
  while (selector_rows_->rowCount() > 0) {
    const auto row = selector_rows_->takeRow(0);
    for (QLayoutItem * item : {row.labelItem, row.fieldItem}) {
      if (item && item->widget()) {
        item->widget()->hide();
        item->widget()->deleteLater();
      }
      delete item;
    }
  }
}

void TuningPanel::render()
{
  const auto names = selectors();
  clearSelectors();
  for (const auto & name : names) {
    const ParamInfo & info = params_.at(name);
    auto * combo = new QComboBox;
    for (const auto & choice : selectorChoices(name, parseChoices(info.descriptor.description))) {
      combo->addItem(QString::fromStdString(choice));
    }
    const QString current = QString::fromStdString(info.value.as_string());
    if (combo->findText(current) < 0) {
      combo->addItem(current);
    }
    combo->setCurrentText(current);
    combo->setEnabled(!info.descriptor.read_only);
    combo->setToolTip(describe(info));
    connect(combo, QOverload<int>::of(&QComboBox::activated), this, [this, name, combo](int index) {
      onSelectorActivated(name, combo, index);
    });
    selector_rows_->addRow(QString::fromStdString(name), combo);
  }
  form_ = new ParamForm(params_, names, show_all_check_->isChecked());
  connect(form_, &ParamForm::edited, this, &TuningPanel::onEdited);
  scroll_->setWidget(form_);  // deletes the previous form
  dirty_.clear();             // the new form shows the stored values
}

void TuningPanel::onEdited(const QString & name)
{
  dirty_.insert(name.toStdString());
  if (live_check_->isChecked()) {
    onApply();
  } else {
    setStatus(
      status_label_, std::to_string(dirty_.size()) + " change(s) pending: Apply", Tone::Busy);
  }
}

void TuningPanel::onApply()
{
  if (!client_ || !form_ || dirty_.empty()) {
    return;
  }
  std::vector<rclcpp::Parameter> changes;
  for (const auto & name : dirty_) {
    std::string error;
    const auto value = form_->value(name, error);
    if (!value) {
      setStatus(status_label_, name + ": " + error, Tone::Bad);
      return;
    }
    changes.push_back(*value);
  }
  send(changes, false);
}

void TuningPanel::onSelectorActivated(const std::string & name, QComboBox * combo, int index)
{
  if (!client_ || index < 0) {
    return;
  }
  send({rclcpp::Parameter(name, combo->itemText(index).toStdString())}, true);
}

void TuningPanel::send(const std::vector<rclcpp::Parameter> & params, bool rerender)
{
  // The request keeps its own client: a Load of another node meanwhile cannot redirect it.
  auto client = client_;
  const int generation = generation_;
  const std::string target = target_;
  client->set_parameters(
    params, [this, client, generation, target, params, rerender](
              std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
      const auto results = future.get();
      const bool current = generation == generation_;
      std::string failures;
      for (size_t i = 0; i < results.size() && i < params.size(); ++i) {
        const std::string & name = params[i].get_name();
        if (!results[i].successful) {
          failures += name + ": " + results[i].reason + "\n";
        } else if (current && params_.count(name)) {
          params_.at(name).value = params[i];
          dirty_.erase(name);
        }
      }
      // Rebuilding the form drops edits still waiting for Apply: say so, never silently.
      std::string discarded;
      if (current && rerender) {
        if (!dirty_.empty()) {
          discarded = "; " + std::to_string(dirty_.size()) + " pending change(s) discarded";
        }
        render();
      }
      if (failures.empty()) {
        setStatus(
          status_label_,
          "applied " + std::to_string(params.size()) + " parameter(s) to " + target + discarded,
          discarded.empty() ? Tone::Good : Tone::Warn);
      } else {
        setStatus(status_label_, target + " rejected:\n" + failures, Tone::Bad);
      }
    });
}

std::optional<std::string> TuningPanel::parametersFile(std::string & error) const
{
  if (params_.empty() || !form_) {
    error = "nothing loaded";
    return std::nullopt;
  }
  std::vector<rclcpp::Parameter> values;
  for (const auto & [name, info] : params_) {
    (void)info;
    std::string value_error;
    const auto value = form_->value(name, value_error);
    if (!value) {
      error = name + ": " + value_error;
      return std::nullopt;
    }
    values.push_back(*value);
  }
  // The full name ("/robot/planner_node") matches the node under any namespace, on every distro.
  return parametersYaml(target_, values);
}

void TuningPanel::onSaveYaml()
{
  std::string error;
  const auto yaml = parametersFile(error);
  if (!yaml) {
    setStatus(status_label_, error, params_.empty() ? Tone::Warn : Tone::Bad);
    return;
  }
  const std::string node_name = target_.substr(target_.find_last_of('/') + 1);
  const QString path = QFileDialog::getSaveFileName(
    this, "Save parameters",
    QDir::homePath() + "/" + QString::fromStdString(node_name) + "_tuned.yaml", "YAML (*.yaml)");
  if (path.isEmpty()) {
    return;
  }
  QSaveFile file(path);  // written to a temporary file, renamed on commit
  const QByteArray text = QByteArray::fromStdString(*yaml);
  const bool ok =
    file.open(QIODevice::WriteOnly) && file.write(text) == text.size() && file.commit();
  setStatus(
    status_label_, ok ? "saved " + path.toStdString() : "could not write " + path.toStdString(),
    replyTone(ok));
}

}  // namespace dharma_rviz

PLUGINLIB_EXPORT_CLASS(dharma_rviz::TuningPanel, rviz_common::Panel)
