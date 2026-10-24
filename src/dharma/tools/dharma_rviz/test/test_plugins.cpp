#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <string>
#include <vector>

#include <QApplication>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

// The plugin description lists every panel and each one loads through pluginlib like RViz does.
TEST(Plugins, EveryPanelLoads)
{
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  int argc = 1;
  char name[] = "test_plugins";
  char * argv[] = {name, nullptr};
  QApplication app(argc, argv);
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    const auto declared = loader.getDeclaredClasses();
    for (const std::string panel :
         {"dharma_rviz/ControlPanel", "dharma_rviz/SafetyPanel", "dharma_rviz/StatusPanel",
          "dharma_rviz/TuningPanel", "dharma_rviz/TagPanel"}) {
      ASSERT_NE(std::find(declared.begin(), declared.end(), panel), declared.end()) << panel;
      auto instance = loader.createSharedInstance(panel);
      ASSERT_NE(instance, nullptr) << panel;
      instance->onInitialize();
      QApplication::processEvents();
    }
  }
  rclcpp::shutdown();
}
