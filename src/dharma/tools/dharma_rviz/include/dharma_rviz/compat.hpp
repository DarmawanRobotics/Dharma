#pragma once

// rclcpp differences between Foxy (rclcpp 2.x) and Humble / Jazzy, kept in one place.

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/srv/describe_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

// rclcpp/version.h appeared after Foxy; Humble is rclcpp 16.
#if __has_include(<rclcpp/version.h>)
#include <rclcpp/version.h>
#endif
#if defined(RCLCPP_VERSION_MAJOR) && RCLCPP_VERSION_MAJOR >= 16
#define DHARMA_RVIZ_LEGACY_RCLCPP 0
#else
#define DHARMA_RVIZ_LEGACY_RCLCPP 1
#endif

namespace dharma_rviz::compat
{

/// Drops a request that will not be answered any more.
using Cancel = std::function<void()>;

/// Send a request; the returned function forgets it (no callback after a timeout).
///
/// Foxy has no request ids on the future and no Client::remove_pending_request: there the
/// caller's own flag ignores a late answer, whose entry the client frees when it arrives.
template <typename ServiceT, typename CallbackT>
Cancel sendRequest(
  const std::shared_ptr<rclcpp::Client<ServiceT>> & client,
  std::shared_ptr<typename ServiceT::Request> request, CallbackT && callback)
{
#if DHARMA_RVIZ_LEGACY_RCLCPP
  client->async_send_request(request, std::forward<CallbackT>(callback));
  return []() {};
#else
  const int64_t id =
    client->async_send_request(request, std::forward<CallbackT>(callback)).request_id;
  std::weak_ptr<rclcpp::Client<ServiceT>> weak = client;
  return [weak, id]() {
    if (auto alive = weak.lock()) {
      alive->remove_pending_request(id);
    }
  };
#endif
}

/// AsyncParametersClient with describe_parameters() on every distro (Foxy lacks it).
class ParametersClient : public rclcpp::AsyncParametersClient
{
public:
  using Descriptors = std::vector<rcl_interfaces::msg::ParameterDescriptor>;
  using DescribeCallback = std::function<void(std::shared_future<Descriptors>)>;

  /// remote is the fully qualified name of the node whose parameters are used.
  ParametersClient(const rclcpp::Node::SharedPtr & node, const std::string & remote);

  /// Descriptors of names, in the same order; callback runs on the node's executor.
  void describe(const std::vector<std::string> & names, DescribeCallback callback);

private:
#if DHARMA_RVIZ_LEGACY_RCLCPP
  rclcpp::Client<rcl_interfaces::srv::DescribeParameters>::SharedPtr describe_client_;
#endif
};

}  // namespace dharma_rviz::compat
