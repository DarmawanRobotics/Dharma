#pragma once

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>

#include "dharma_rviz/ros_panel.hpp"
#include "dharma_rviz/tuning/param_editor.hpp"
#include "dharma_rviz/tuning/param_form.hpp"
#include "dharma_rviz/tuning/param_loader.hpp"

namespace dharma_rviz
{

/// Live parameter editor for any node: ranges and read-only from the node's descriptors,
/// implementation selection (controller / policy), apply on demand (or on change) and YAML export.
///
/// Never blocks the Qt thread (ParamLoader); every set request keeps its own client and load
/// generation, so a late answer for a previous target never mixes into the current form.
class TuningPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit TuningPanel(QWidget * parent = nullptr);

protected:
  void setupRos() override {}

private Q_SLOTS:
  void onRefreshNodes();
  void onLoad();
  void onApply();
  void onSaveYaml();
  void onSelectorActivated(int index);
  void onEdited(const QString & name);

private:
  /// Rebuild the form from params_.
  void render();
  /// Send parameters; on success store them and optionally rebuild the form.
  void send(const std::vector<rclcpp::Parameter> & params, bool rerender);
  /// The parameter that selects an implementation ("" if none).
  std::string selector() const;

  QComboBox * node_combo_;
  QPushButton * refresh_button_;
  QPushButton * load_button_;
  QLabel * selector_label_;
  QComboBox * selector_combo_;
  QCheckBox * live_check_;
  QCheckBox * show_all_check_;
  QScrollArea * scroll_;
  QPushButton * apply_button_;
  QPushButton * save_button_;
  QLabel * status_label_;
  ParamForm * form_{nullptr};
  ParamLoader * loader_{nullptr};

  std::shared_ptr<rclcpp::AsyncParametersClient> client_;
  int generation_{0};
  std::string target_;
  std::map<std::string, ParamInfo> params_;
  std::set<std::string> dirty_;
};

}  // namespace dharma_rviz
