#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <QApplication>
#include <QPushButton>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>

/// Offscreen Qt application, rclcpp and a server node pumped together with Qt events.
class PanelTest : public ::testing::Test
{
protected:
  /// Qt and rclcpp once per process (here, not in SetUpTestSuite: Foxy's gtest 1.8 lacks it).
  static void initOnce()
  {
    setenv("QT_QPA_PLATFORM", "offscreen", 1);
    static int argc = 1;
    static char name[] = "test_panels";
    static char * argv[] = {name, nullptr};
    if (QApplication::instance() == nullptr) {
      new QApplication(argc, argv);
    }
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void SetUp() override
  {
    initOnce();
    static int count = 0;
    server_ = std::make_shared<rclcpp::Node>("test_server_" + std::to_string(count++));
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(server_);
  }

  void TearDown() override
  {
    executor_->remove_node(server_);
    server_.reset();
  }

  /// Pump Qt events and the server until cond holds; false after timeout_sec.
  bool waitFor(const std::function<bool()> & cond, double timeout_sec = 5.0)
  {
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (std::chrono::steady_clock::now() < deadline) {
      pump();
      if (cond()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return cond();
  }

  /// Pump for a while (lets timers and late answers through).
  void settle(double sec)
  {
    waitFor([]() { return false; }, sec);
  }

  void pump()
  {
    QApplication::processEvents(QEventLoop::AllEvents, 10);
    executor_->spin_some(std::chrono::milliseconds(0));
  }

public:
  /// The button of a panel with exactly this text (nullptr if none).
  static QPushButton * button(QWidget * panel, const QString & text)
  {
    for (auto * candidate : panel->findChildren<QPushButton *>()) {
      if (candidate->text() == text) {
        return candidate;
      }
    }
    return nullptr;
  }

protected:
  rclcpp::Node::SharedPtr server_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};
