// The drive is a pluginlib plugin, and a plugin that does not register looks exactly like a plugin
// that is never asked for: no topic, no error, nothing in the log. This test asks pluginlib for the
// class by the name the URDF uses, so a registration fault fails here instead of in a simulation.
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "pluginlib/class_loader.hpp"
#include "webots_ros2_driver/PluginInterface.hpp"

TEST(WnavDriverPlugin, theClassTheUrdfNamesIsRegistered)
{
  pluginlib::ClassLoader<webots_ros2_driver::PluginInterface> loader(
    "webots_ros2_driver", "webots_ros2_driver::PluginInterface");
  const auto classes = loader.getDeclaredClasses();
  bool found = false;
  for (const auto & name : classes) {
    if (name == "wnav_driver::WnavDriver") found = true;
  }
  EXPECT_TRUE(found) << "declared classes are: " << [&classes] {
    std::string all;
    for (const auto & n : classes) all += n + " ";
    return all;
  }();

  webots_ros2_driver::PluginInterface * instance = nullptr;
  ASSERT_NO_THROW(instance = loader.createClassInstance("wnav_driver::WnavDriver"));
  EXPECT_NE(instance, nullptr);
  delete instance;
}
