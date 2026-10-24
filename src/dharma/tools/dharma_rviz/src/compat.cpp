#include "dharma_rviz/compat.hpp"

#include <future>

namespace dharma_rviz::compat
{

ParametersClient::ParametersClient(const rclcpp::Node::SharedPtr & node, const std::string & remote)
: rclcpp::AsyncParametersClient(node, remote)
{
#if DHARMA_RVIZ_LEGACY_RCLCPP
  describe_client_ = node->create_client<rcl_interfaces::srv::DescribeParameters>(
    remote + "/describe_parameters", rmw_qos_profile_parameters);
#endif
}

void ParametersClient::describe(const std::vector<std::string> & names, DescribeCallback callback)
{
#if DHARMA_RVIZ_LEGACY_RCLCPP
  using Service = rcl_interfaces::srv::DescribeParameters;
  auto request = std::make_shared<Service::Request>();
  request->names = names;
  describe_client_->async_send_request(
    request, [callback](rclcpp::Client<Service>::SharedFuture future) {
      auto promise = std::make_shared<std::promise<Descriptors>>();
      promise->set_value(future.get()->descriptors);
      callback(promise->get_future().share());
    });
#else
  describe_parameters(names, std::move(callback));
#endif
}

}  // namespace dharma_rviz::compat
