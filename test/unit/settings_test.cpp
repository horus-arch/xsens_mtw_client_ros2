/**
 * @file settings_test.cpp
 * @brief Each parameter must reach its setting of the library, and have the same default.
 */

#include "xsens_mtw_client_ros2/settings.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace xsens_mtw_client_ros2
{
namespace
{

namespace mtw = xsens_mtw_client;
using Values =
  std::map<std::string, std::string>; /**< the text of each setting, by its parameter */

/** @brief Writes the settings of the library into a list, each with the name of its parameter. */
class Lister
{
public:
  /**
   * @brief Lists the settings.
   * @param s The settings.
   */
  explicit Lister(const mtw::Settings & s)
  {
    add("pelvis.id", s.sensors.at(0).id);
    add("rate", s.rate);
    add("station", s.station);
    add("radio_channel", s.radio_channel);
    add("only_listed", s.only_listed);
    add("connect_timeout", s.connect_timeout.count());
    add("lost_timeout", s.lost_timeout.count());
    add("critical", s.critical.at(0));
    add("time_source", static_cast<int>(s.time_source));
    add("magnetic_unit", s.magnetic_unit);
    add("filter", static_cast<int>(s.filter));
    add("magnetometer", s.magnetometer);
    add("calibration_duration", s.calibration_duration.count());
    add("sync_input.use_1", s.sync.input.use_1);
    add("sync_input.use_2", s.sync.input.use_2);
    add("sync_input.edge", static_cast<int>(s.sync.input.edge));
    addOutput("sync_output_1.", s.sync.output_1);
    addOutput("sync_output_2.", s.sync.output_2);
  }

  Values values; /**< the list */

private:
  /**
   * @brief Adds one setting.
   * @param name Its name.
   * @param value Its value.
   */
  template <typename Value>
  void add(const std::string & name, const Value & value)
  {
    std::ostringstream text;
    text << value;
    values[name] = text.str();
  }

  /**
   * @brief Adds the settings of a sync output.
   * @param group The begin of their names.
   * @param s The settings.
   */
  void addOutput(const std::string & group, const mtw::SyncOutputSettings & s)
  {
    add(group + "event", static_cast<int>(s.event));
    add(group + "is_falling", s.is_falling);
    add(group + "pulse", s.pulse.count());
  }
};

/**
 * @brief Reads the settings of a node with one sensor.
 * @param changes Parameters with another value than their default.
 * @param all Gets all parameters of the node, when it is wanted.
 * @return The settings for the library, as a list.
 */
Values valuesWith(
  std::vector<rclcpp::Parameter> changes, std::vector<rclcpp::Parameter> * all = nullptr)
{
  changes.emplace_back("sensors", std::vector<std::string>{"pelvis"});
  const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "settings", rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
  const std::vector<std::string> before = node->list_parameters({}, 0).names;
  const xsens_mtw::ParamListener listener(node);
  if (all != nullptr) {
    for (const std::string & name : node->list_parameters({}, 0).names) {
      if (std::find(before.begin(), before.end(), name) == before.end()) {
        all->push_back(node->get_parameter(name));
      }
    }
  }
  return Lister(settingsOf(listener.get_params())).values;
}

/**
 * @brief Finds another value that a parameter can have.
 * @param parameter The parameter with its default.
 * @return The parameter with another value.
 */
rclcpp::Parameter changed(const rclcpp::Parameter & parameter)
{
  const std::string & name = parameter.get_name();
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
      return {name, !parameter.as_bool()};
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return {name, parameter.as_int() - 3};
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return {name, 0.5 * parameter.as_double() + 0.25};
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      return {name, std::vector<std::string>{"none"}};
    default:
      break;
  }
  const std::string last = name.substr(name.rfind('.') + 1);
  const std::map<std::string, std::string> choices{
    {"filter", "xsens_human"}, {"edge", "both"}, {"event", "request"}, {"time_source", "arrival"}};
  const auto choice = choices.find(last);
  return {name, choice == choices.end() ? "something" : choice->second};
}

TEST(SettingsTest, TheDefaultsAreThoseOfTheLibrary)
{
  mtw::Settings settings;
  settings.sensors.emplace_back().name = "pelvis";
  EXPECT_EQ(valuesWith({}), Lister(settings).values);
}

TEST(SettingsTest, EachParameterChangesOnlyItsSetting)
{
  /* These are only for the node. */
  const std::vector<std::string> of_the_node{
    "sensors",          "pelvis.segment",           "pelvis.frame",     "publish_together",
    "publish_pressure", "calibrate_imu_at_connect", "battery_interval", "low_battery",
    "low_data",         "diagnostics_period"};
  std::vector<rclcpp::Parameter> all;
  const Values defaults = valuesWith({}, &all);
  EXPECT_EQ(all.size(), defaults.size() + of_the_node.size());
  for (const rclcpp::Parameter & parameter : all) {
    const std::string & name = parameter.get_name();
    if (std::find(of_the_node.begin(), of_the_node.end(), name) != of_the_node.end()) {
      continue;
    }
    const Values values = valuesWith({changed(parameter)});
    std::vector<std::string> different;
    for (const auto & [key, value] : values) {
      if (defaults.at(key) != value) {
        different.push_back(key);
      }
    }
    EXPECT_EQ(different, std::vector<std::string>{name});
  }
}

TEST(SettingsTest, TheNamesOfAChoiceAreRight)
{
  const auto with = [](const std::string & name, const std::string & value) {
    const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "settings",
      rclcpp::NodeOptions().parameter_overrides({{name, value}}).use_global_arguments(false));
    return settingsOf(xsens_mtw::ParamListener(node).get_params());
  };
  EXPECT_EQ(with("filter", "none").filter, mtw::Filter::NONE);
  EXPECT_EQ(with("filter", "complementary").filter, mtw::Filter::COMPLEMENTARY);
  EXPECT_EQ(with("filter", "xsens_human").filter, mtw::Filter::XSENS_HUMAN);
  EXPECT_EQ(with("filter", "xsens_vru").filter, mtw::Filter::XSENS_VRU);
  EXPECT_EQ(with("filter", "vqf").filter, mtw::Filter::VQF);
  EXPECT_EQ(with("sync_input.edge", "falling").sync.input.edge, mtw::SyncEdge::FALLING);
  EXPECT_EQ(with("sync_input.edge", "both").sync.input.edge, mtw::SyncEdge::BOTH);
  EXPECT_EQ(with("sync_output_1.event", "sample").sync.output_1.event, mtw::SyncEvent::SAMPLE);
  EXPECT_EQ(with("sync_output_2.event", "ready").sync.output_2.event, mtw::SyncEvent::READY);
  EXPECT_EQ(with("sync_output_2.event", "request").sync.output_2.event, mtw::SyncEvent::REQUEST);
  EXPECT_ANY_THROW(with("filter", "madgwick"));
  EXPECT_ANY_THROW(with("sync_input.edge", "up"));
  EXPECT_ANY_THROW(with("sync_output_1.event", "start"));
}

}  // namespace
}  // namespace xsens_mtw_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
