#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <QLabel>
#include <QObject>

#include <dharma_interfaces/msg/control_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/control_panel.hpp"
#include "dharma_rviz/safety_panel.hpp"
#include "dharma_rviz/service_caller.hpp"
#include "dharma_rviz/status_panel.hpp"
#include "dharma_rviz/tag_panel.hpp"
#include "panel_fixture.hpp"

using dharma_interfaces::msg::ControlStatus;
using std_srvs::srv::Trigger;

namespace dharma_rviz
{

namespace
{
/// Count the nodes whose name starts with prefix.
int countNodes(const rclcpp::Node::SharedPtr & node, const std::string & prefix)
{
  int count = 0;
  for (const auto & name : node->get_node_names()) {
    count += name.rfind(prefix, 0) == 0 ? 1 : 0;
  }
  return count;
}

rclcpp::Publisher<ControlStatus>::SharedPtr controlPublisher(const rclcpp::Node::SharedPtr & node)
{
  return node->create_publisher<ControlStatus>("control/status", rclcpp::QoS(1).transient_local());
}

ControlStatus controlStatus(bool estop)
{
  ControlStatus msg;
  msg.estop = estop;
  msg.estop_reasons = estop ? std::vector<std::string>{"operator"} : std::vector<std::string>{};
  msg.armed = !estop;
  msg.field = ControlStatus::FIELD_CLEAR;
  msg.clearance = 1.5f;
  msg.speed_scale = 1.0f;
  return msg;
}

/// True when a label of the panel starts with text (a stale suffix may follow).
bool hasLabel(QWidget * panel, const QString & text)
{
  for (auto * label : panel->findChildren<QLabel *>()) {
    if (label->text().startsWith(text)) {
      return true;
    }
  }
  return false;
}
}  // namespace

// Finding #10: every panel instance has its own node (two Mission panels coexist).
TEST_F(PanelTest, PanelsGetUniqueNodeNames)
{
  auto first = std::make_unique<ControlPanel>();
  auto second = std::make_unique<ControlPanel>();
  auto status = std::make_unique<StatusPanel>();
  first->onInitialize();
  second->onInitialize();
  status->onInitialize();
  EXPECT_TRUE(waitFor([this]() { return countNodes(server_, "/dharma_rviz_mission_") == 2; }));
  EXPECT_TRUE(waitFor([this]() { return countNodes(server_, "/dharma_rviz_status_") == 1; }));
}

// Finding #16: a call that never returns fails after the timeout, exactly once.
TEST_F(PanelTest, ServiceCallTimesOut)
{
  // The server node is never spun, so the request is never answered (works on every distro;
  // Foxy has no deferred service callbacks).
  auto held = std::make_shared<rclcpp::Node>("test_held_never");
  auto service = held->create_service<Trigger>(
    "test/never", [](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response>) {});
  auto client_node = std::make_shared<rclcpp::Node>("test_caller_timeout");
  executor_->add_node(client_node);
  auto client = client_node->create_client<Trigger>("test/never");
  ASSERT_TRUE(waitFor([&client]() { return client->service_is_ready(); }));

  QObject context;
  ServiceCaller caller(&context);
  int calls = 0;
  bool success = true;
  std::string message;
  caller.call(
    client, std::make_shared<Trigger::Request>(),
    [&](bool ok, const std::string & text) {
      ++calls;
      success = ok;
      message = text;
    },
    std::chrono::milliseconds(300));
  EXPECT_TRUE(waitFor([&calls]() { return calls > 0; }, 3.0));
  settle(0.5);
  EXPECT_EQ(calls, 1);
  EXPECT_FALSE(success);
  EXPECT_NE(message.find("no response"), std::string::npos) << message;
  executor_->remove_node(client_node);
}

TEST_F(PanelTest, ServiceCallReportsUnavailableAndSuccess)
{
  auto client_node = std::make_shared<rclcpp::Node>("test_caller_ok");
  executor_->add_node(client_node);
  QObject context;
  ServiceCaller caller(&context);

  auto missing = client_node->create_client<Trigger>("test/missing");
  bool missing_ok = true;
  std::string missing_message;
  caller.call(
    missing, std::make_shared<Trigger::Request>(), [&](bool ok, const std::string & text) {
      missing_ok = ok;
      missing_message = text;
    });
  EXPECT_FALSE(missing_ok);  // reported at once, nothing waits
  EXPECT_NE(missing_message.find("not available"), std::string::npos);

  auto service = server_->create_service<Trigger>(
    "test/ok", [](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
      response->success = true;
      response->message = "done";
    });
  auto client = client_node->create_client<Trigger>("test/ok");
  ASSERT_TRUE(waitFor([&client]() { return client->service_is_ready(); }));
  int calls = 0;
  std::string message;
  caller.call(client, std::make_shared<Trigger::Request>(), [&](bool ok, const std::string & text) {
    calls += ok ? 1 : 100;
    message = text;
  });
  EXPECT_TRUE(waitFor([&calls]() { return calls > 0; }));
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(message, "done");
  executor_->remove_node(client_node);
}

// Finding #11: Start (and Go) are disabled while control/status reports the e-stop.
TEST_F(PanelTest, MissionStartDisabledDuringEstop)
{
  auto panel = std::make_unique<ControlPanel>();
  panel->onInitialize();
  QPushButton * start = button(panel.get(), "Start");
  QPushButton * stop = button(panel.get(), "Stop");
  QPushButton * go = button(panel.get(), "Go");
  ASSERT_NE(start, nullptr);
  ASSERT_NE(stop, nullptr);
  ASSERT_NE(go, nullptr);
  EXPECT_TRUE(start->isEnabled());

  auto publisher = controlPublisher(server_);
  publisher->publish(controlStatus(true));
  EXPECT_TRUE(waitFor([start]() { return !start->isEnabled(); }));
  EXPECT_FALSE(go->isEnabled());
  EXPECT_TRUE(stop->isEnabled());  // stopping is always possible

  publisher->publish(controlStatus(false));
  EXPECT_TRUE(waitFor([start]() { return start->isEnabled(); }));
  EXPECT_TRUE(go->isEnabled());
}

// Finding #11: the E-STOP button stays enabled during an e-stop and calls the service and the
// request topic on every press.
TEST_F(PanelTest, SafetyEstopAlwaysEnabled)
{
  std::atomic<int> engaged{0};
  std::atomic<int> requests{0};
  auto service = server_->create_service<Trigger>(
    "control/estop/engage",
    [&engaged](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
      ++engaged;
      response->success = true;
      response->message = "engaged";
    });
  auto sub = server_->create_subscription<std_msgs::msg::String>(
    "control/estop_request", rclcpp::QoS(20),
    [&requests](const std_msgs::msg::String::SharedPtr) { ++requests; });

  auto panel = std::make_unique<SafetyPanel>();
  panel->onInitialize();
  auto publisher = controlPublisher(server_);
  publisher->publish(controlStatus(true));
  QPushButton * estop = button(panel.get(), "E-STOP");
  ASSERT_NE(estop, nullptr);
  settle(0.3);
  EXPECT_TRUE(estop->isEnabled());

  // Wait until the panel sees the service and the subscription, then press twice.
  // Wait until the panel's node is discovered, then give its client time to see the service.
  ASSERT_TRUE(waitFor([this]() { return countNodes(server_, "/dharma_rviz_safety_") > 0; }));
  ASSERT_TRUE(waitFor([this]() { return server_->count_publishers("control/estop_request") > 0; }));
  settle(1.0);
  estop->click();
  estop->click();
  EXPECT_TRUE(waitFor([&]() { return engaged == 2 && requests == 2; }));
  EXPECT_TRUE(estop->isEnabled());
}

// The mode line names the docking source in AUTO and the remote source in REMOTE.
TEST_F(PanelTest, SafetyModeNamesWhoDrives)
{
  auto panel = std::make_unique<SafetyPanel>();
  panel->onInitialize();
  auto publisher = controlPublisher(server_);
  ControlStatus msg = controlStatus(false);
  msg.mode = ControlStatus::MODE_AUTO;
  msg.remote_source = "joy";
  msg.docking_source = "docking";
  publisher->publish(msg);
  EXPECT_TRUE(waitFor([&panel]() { return hasLabel(panel.get(), "AUTO (docking: docking)"); }));

  msg.mode = ControlStatus::MODE_REMOTE;
  publisher->publish(msg);
  EXPECT_TRUE(waitFor([&panel]() { return hasLabel(panel.get(), "REMOTE (joy)"); }));
}

// The diagnostics line is robot-agnostic: no vendor value keys are appended to the message.
TEST_F(PanelTest, StatusDiagnosticsShowTheMessageOnly)
{
  auto panel = std::make_unique<StatusPanel>();
  panel->onInitialize();
  auto publisher =
    server_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  diagnostic_msgs::msg::DiagnosticArray array;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  status.name = "driver";
  status.message = "warm";
  diagnostic_msgs::msg::KeyValue mode;
  mode.key = "control_mode";
  mode.value = "vendor_mode";
  status.values.push_back(mode);
  array.status.push_back(status);
  EXPECT_TRUE(waitFor([&]() {
    publisher->publish(array);
    return hasLabel(panel.get(), "WARN driver: warm");
  }));
  EXPECT_FALSE(hasLabel(panel.get(), "WARN driver: warm | vendor_mode"));
}

// Finding #16: the tag buttons are disabled while a call runs and come back with the answer.
TEST_F(PanelTest, TagButtonsComeBackAfterTheReply)
{
  // The server node is spun only when the test answers (Foxy has no deferred responses).
  auto held = std::make_shared<rclcpp::Node>("test_held_tags");
  int answered = 0;
  auto service = held->create_service<Trigger>(
    "localization/record_tags",
    [&answered](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
      ++answered;
      response->success = true;
      response->message = "recorded 2 tags";
    });
  auto panel = std::make_unique<TagPanel>();
  panel->onInitialize();
  QPushButton * record = button(panel.get(), "Record Tag Poses");
  QPushButton * localize = button(panel.get(), "Localize from Tag");
  ASSERT_NE(record, nullptr);
  ASSERT_NE(localize, nullptr);

  // Unavailable service: the buttons never stay disabled.
  localize->click();
  EXPECT_TRUE(record->isEnabled());
  EXPECT_TRUE(localize->isEnabled());

  ASSERT_TRUE(waitFor([this]() { return countNodes(server_, "/dharma_rviz_tags_") > 0; }));
  settle(1.0);  // the panel's client discovers the service
  record->click();
  EXPECT_FALSE(record->isEnabled());
  EXPECT_FALSE(localize->isEnabled());
  settle(0.5);  // no answer yet: the buttons stay disabled
  EXPECT_FALSE(record->isEnabled());
  EXPECT_FALSE(localize->isEnabled());

  EXPECT_TRUE(waitFor([&]() {
    rclcpp::spin_some(held);
    return answered > 0;
  }));
  EXPECT_TRUE(waitFor([record]() { return record->isEnabled(); }));
  EXPECT_TRUE(localize->isEnabled());
}

}  // namespace dharma_rviz
