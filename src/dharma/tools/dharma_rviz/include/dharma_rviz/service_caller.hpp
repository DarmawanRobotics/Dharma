#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include <QObject>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>

#include "dharma_rviz/compat.hpp"

namespace dharma_rviz
{

/// The outcome of a service call: the server's success and message, or a local failure.
using Reply = std::function<void(bool success, const std::string & message)>;

/// Default time a panel waits for a service response.
constexpr std::chrono::milliseconds kDefaultTimeout{5000};

/// Asynchronous service calls with a timeout; everything runs on the Qt thread.
///
/// Never blocks: an unavailable service fails at once, a response arrives through the panel's
/// executor (spun from a QTimer) and a missing response fails after the timeout, so a panel
/// never waits forever with its buttons disabled.
class ServiceCaller
{
public:
  /// context owns the timeout timers (the panel); they die with it.
  explicit ServiceCaller(QObject * context) : context_(context) {}

  /// Call a service whose response has success and message; done is called exactly once.
  template <typename ServiceT>
  void call(
    const std::shared_ptr<rclcpp::Client<ServiceT>> & client,
    std::shared_ptr<typename ServiceT::Request> request, Reply done,
    std::chrono::milliseconds timeout = kDefaultTimeout) const
  {
    const std::string name = client->get_service_name();
    if (!client->service_is_ready()) {
      done(false, name + " is not available");
      return;
    }
    auto finished = std::make_shared<bool>(false);
    const compat::Cancel cancel = compat::sendRequest(
      client, request, [done, finished](typename rclcpp::Client<ServiceT>::SharedFuture future) {
        if (*finished) {
          return;
        }
        *finished = true;
        const auto response = future.get();
        done(response->success, response->message);
      });
    QTimer::singleShot(timeout, context_, [cancel, done, finished, name, timeout]() {
      if (*finished) {
        return;
      }
      *finished = true;
      cancel();
      done(false, name + ": no response within " + std::to_string(timeout.count() / 1000) + " s");
    });
  }

private:
  QObject * context_;
};

}  // namespace dharma_rviz
