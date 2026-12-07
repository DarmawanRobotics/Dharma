#pragma once

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>

#include "dharma_rviz/ros_panel.hpp"
#include "dharma_rviz/tuning/param_editor.hpp"
#include "dharma_rviz/tuning/param_form.hpp"
#include "dharma_rviz/tuning/param_loader.hpp"

namespace dharma_rviz
{

/// Live parameter editor for any node: ranges, read-only, implementations, apply, YAML export.
class TuningPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit TuningPanel(QWidget * parent = nullptr);

  /// The parameter file Save YAML writes for the loaded node (empty with error if none).
  std::optional<std::string> parametersFile(std::string & error) const;

protected:
  /// Fill the node list from the graph.
  void setupRos() override;
  /// Fill the node list again while discovery has not found any node yet.
  void onTick() override;

private Q_SLOTS:
  void onRefreshNodes();
  void onLoad();
  void onApply();
  void onSaveYaml();
  void onEdited(const QString & name);

private:
  /// Rebuild the form from params_.
  void render();
  /// Send parameters; on success store them and optionally rebuild the form.
  void send(const std::vector<rclcpp::Parameter> & params, bool rerender);
  /// The parameters of the node that select an implementation (controller, policy, ...).
  std::vector<std::string> selectors() const;
  /// Remove the selector combo boxes.
  void clearSelectors();
  /// Send the choice of a selector's combo box; the form is rebuilt on success.
  void onSelectorActivated(const std::string & name, QComboBox * combo, int index);

  QComboBox * node_combo_;
  QPushButton * refresh_button_;
  QPushButton * load_button_;
  QFormLayout * selector_rows_;
  QCheckBox * live_check_;
  QCheckBox * show_all_check_;
  QScrollArea * scroll_;
  QPushButton * apply_button_;
  QPushButton * save_button_;
  QLabel * status_label_;
  ParamForm * form_{nullptr};
  ParamLoader * loader_{nullptr};

  std::shared_ptr<compat::ParametersClient> client_;
  int generation_{0};
  std::string target_;
  std::map<std::string, ParamInfo> params_;
  std::set<std::string> dirty_;
};

}  // namespace dharma_rviz
