#include "dharma_rviz/tuning/param_loader.hpp"

#include <QTimer>

#include "dharma_rviz/common/params.hpp"

namespace dharma_rviz
{

namespace
{
constexpr int kReadyPollMs = 100;
constexpr int kReadyAttempts = 30;  // 3 s for the parameter services to appear
constexpr int kLoadTimeoutMs = 5000;
}  // namespace

void ParamLoader::load(
  const std::shared_ptr<Client> & client, const std::string & target, Done done)
{
  const int generation = ++generation_;
  loading_ = true;
  target_ = target;
  done_ = std::move(done);
  awaitReady(client, generation, kReadyAttempts);
}

void ParamLoader::awaitReady(std::weak_ptr<Client> weak, int generation, int attempts_left)
{
  auto client = weak.lock();
  if (!client || generation != generation_) {
    return;
  }
  if (client->service_is_ready()) {
    list(client, generation);
    return;
  }
  if (attempts_left <= 0) {
    finish(generation, false, target_ + " is not running (no parameter services)", {});
    return;
  }
  QTimer::singleShot(kReadyPollMs, this, [this, weak, generation, attempts_left]() {
    awaitReady(weak, generation, attempts_left - 1);
  });
}

void ParamLoader::list(const std::shared_ptr<Client> & client, int generation)
{
  QTimer::singleShot(kLoadTimeoutMs, this, [this, generation]() {
    finish(generation, false, target_ + " did not answer", {});
  });
  std::weak_ptr<Client> weak = client;
  client->list_parameters(
    {}, rcl_interfaces::srv::ListParameters::Request::DEPTH_RECURSIVE,
    [this, weak, generation](std::shared_future<rcl_interfaces::msg::ListParametersResult> listed) {
      std::vector<std::string> names;
      for (const auto & name : listed.get().names) {
        if (!hiddenParameter(name)) {
          names.push_back(name);
        }
      }
      describe(weak, generation, names);
    });
}

void ParamLoader::describe(
  const std::weak_ptr<Client> & weak, int generation, const std::vector<std::string> & names)
{
  auto client = weak.lock();
  if (!client || generation != generation_) {
    return;
  }
  client->describe_parameters(
    names, [this, weak, generation, names](std::shared_future<Descriptors> described) {
      fetchValues(weak, generation, names, described.get());
    });
}

void ParamLoader::fetchValues(
  const std::weak_ptr<Client> & weak, int generation, const std::vector<std::string> & names,
  const Descriptors & descriptors)
{
  auto client = weak.lock();
  if (!client || generation != generation_) {
    return;
  }
  client->get_parameters(
    names, [this, generation, descriptors](std::shared_future<std::vector<rclcpp::Parameter>> got) {
      Params params;
      const auto values = got.get();
      int read_only = 0;
      for (size_t i = 0; i < values.size(); ++i) {
        ParamInfo info{values[i], rcl_interfaces::msg::ParameterDescriptor()};
        if (i < descriptors.size()) {
          info.descriptor = descriptors[i];
        }
        read_only += info.descriptor.read_only ? 1 : 0;
        params.emplace(values[i].get_name(), info);
      }
      const std::string message = "loaded " + std::to_string(params.size()) + " parameters of " +
                                  target_ + " (" + std::to_string(read_only) + " read-only)";
      finish(generation, true, message, std::move(params));
    });
}

void ParamLoader::finish(int generation, bool ok, const std::string & message, Params params)
{
  if (generation != generation_ || !loading_) {
    return;
  }
  loading_ = false;
  if (done_) {
    done_(ok, message, std::move(params));
  }
}

}  // namespace dharma_rviz
