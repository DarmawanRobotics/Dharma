#include "dharma_rviz/tuning/param_form.hpp"

#include <vector>

#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "dharma_rviz/common/params.hpp"
#include "dharma_rviz/common/yaml.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

ParamForm::ParamForm(
  const std::map<std::string, ParamInfo> & params, const std::string & selector, bool show_all,
  QWidget * parent)
: QWidget(parent), params_(params), guard_(new WheelGuard(this))
{
  std::string selected;
  std::vector<std::string> choices;
  const auto it = params_.find(selector);
  if (it != params_.end()) {
    selected = it->second.value.as_string();
    choices = selectorChoices(selector, parseChoices(it->second.descriptor.description));
  }
  std::vector<std::string> names;
  for (const auto & [name, info] : params_) {
    (void)info;
    if (name != selector) {
      names.push_back(name);
    }
  }

  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  for (const auto & group : visibleGroups(names, selected, choices, show_all)) {
    auto * form = new QFormLayout;
    for (const auto & name : names) {
      if (groupOf(name) != group) {
        continue;
      }
      const ParamInfo & info = params_.at(name);
      QWidget * editor =
        makeEditor(info, guard_, [this, name]() { Q_EMIT edited(QString::fromStdString(name)); });
      auto * label = new QLabel(QString::fromStdString(labelOf(name)));
      label->setToolTip(describe(info));
      form->addRow(label, editor);
      editors_[name] = editor;
    }
    layout->addWidget(RosPanel::makeGroup(QString::fromStdString(group), form));
  }
  layout->addStretch();
}

std::optional<rclcpp::Parameter> ParamForm::value(
  const std::string & name, std::string & error) const
{
  const auto param = params_.find(name);
  if (param == params_.end()) {
    error = "unknown parameter " + name;
    return std::nullopt;
  }
  const auto editor = editors_.find(name);
  if (editor == editors_.end()) {
    return param->second.value;  // hidden group: unchanged
  }
  return readEditor(editor->second, param->second.value, error);
}

}  // namespace dharma_rviz
