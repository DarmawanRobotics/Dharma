#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <QObject>

#include <rclcpp/rclcpp.hpp>

#include "dharma_rviz/tuning/param_editor.hpp"

namespace dharma_rviz
{

/// Loads every parameter of a node with its descriptor, without blocking the Qt thread:
/// waits for the parameter services with a timer, then list -> describe -> get, with a timeout.
/// A new load() supersedes the previous one; its late answers are dropped.
class ParamLoader : public QObject
{
  Q_OBJECT

public:
  using Client = rclcpp::AsyncParametersClient;
  using Params = std::map<std::string, ParamInfo>;
  /// ok, message for the status line, the parameters (empty unless ok).
  using Done = std::function<void(bool ok, const std::string & message, Params params)>;

  explicit ParamLoader(QObject * parent = nullptr) : QObject(parent) {}

  /// Load the parameters of client's node; done runs once (unless superseded).
  void load(const std::shared_ptr<Client> & client, const std::string & target, Done done);

private:
  using Descriptors = std::vector<rcl_interfaces::msg::ParameterDescriptor>;

  void awaitReady(std::weak_ptr<Client> weak, int generation, int attempts_left);
  void list(const std::shared_ptr<Client> & client, int generation);
  void describe(
    const std::weak_ptr<Client> & weak, int generation, const std::vector<std::string> & names);
  void fetchValues(
    const std::weak_ptr<Client> & weak, int generation, const std::vector<std::string> & names,
    const Descriptors & descriptors);
  /// Report the result of load generation (once; ignored when superseded).
  void finish(int generation, bool ok, const std::string & message, Params params);

  int generation_{0};
  bool loading_{false};
  std::string target_;
  Done done_;
};

}  // namespace dharma_rviz
