/**
 * @file feature_test.cpp
 * @brief Tests the node with a real station. Lay all sensors flat and still on a table.
 *
 *   ros2 run xsens_mtw_client_ros2 feature_test --ros-args --params-file my_sensors.yaml
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "running_node.hpp"
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

namespace xsens_mtw_client_ros2::test
{
namespace
{

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using human_msgs::msg::InertialSensor;
using human_msgs::msg::InertialSensorArray;
using sensor_msgs::msg::FluidPressure;
using sensor_msgs::msg::TimeReference;
using std_srvs::srv::Trigger;
using Transition = RunningNode::Transition;

constexpr double kEnoughData = 0.9; /**< part of the messages that must arrive */

/** @brief The node, connected and active for all tests. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, and turns the data on. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    setParameter({"publish_together", false});
    setParameter({"sync_output_1.event", "request"});
    std::puts("Waiting for the sensors. Move them, then lay them flat and still on the table.");
    ASSERT_TRUE(running_->change({Transition::TRANSITION_CONFIGURE}));
    ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
    names_ = running_->parameter<std::vector<std::string>>("sensors");
    rate_ = running_->parameter<double>("rate");
    running_->listen(5s); /* the filter finds the vertical */
  }

  /** @brief Closes the station. */
  static void TearDownTestSuite() { running_.reset(); }

  /**
   * @brief Changes a parameter of the node.
   * @param parameter The parameter.
   */
  static void setParameter(const rclcpp::Parameter & parameter)
  {
    const auto result = running_->node->set_parameter(parameter);
    ASSERT_TRUE(result.successful) << result.reason;
  }

  /**
   * @brief Expects that a sensor has an orientation.
   * @param sensor What it measured.
   */
  static void expectOrientation(const InertialSensor & sensor)
  {
    const auto & q = sensor.orientation;
    EXPECT_NEAR(std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z)), 1.0, 0.01) << sensor.name;
  }

  static inline std::unique_ptr<RunningNode> running_; /**< the node */
  static inline std::vector<std::string> names_;       /**< of the sensors */
  static inline double rate_{0.0};                     /**< samples per second [Hz] */
};

TEST_F(FeatureTest, EachSensorHasItsTopic)
{
  for (const std::string & name : names_) {
    const auto messages = running_->collect<InertialSensorArray>(name + "/inertial", 2s);
    const rclcpp::Time now = running_->node->now();
    ASSERT_GT(static_cast<double>(messages.size()), kEnoughData * 2 * rate_) << name;
    for (std::size_t i = 0; i < messages.size(); ++i) {
      ASSERT_EQ(messages[i].sensors.size(), 1U);
      const InertialSensor & sensor = messages[i].sensors.front();
      ASSERT_EQ(sensor.name, name);
      ASSERT_FALSE(sensor.segment.name.empty());
      ASSERT_FALSE(sensor.header.frame_id.empty());
      if (i > 0) {
        ASSERT_GT(
          rclcpp::Time(messages[i].header.stamp), rclcpp::Time(messages[i - 1].header.stamp));
      }
    }
    const rclcpp::Time last(messages.back().header.stamp, now.get_clock_type());
    EXPECT_LT((now - last).seconds(), 0.5) << name;
    EXPECT_GT((now - last).seconds(), 0.0) << name;
    expectOrientation(messages.back().sensors.front());
  }
}

TEST_F(FeatureTest, NoParameterCanBeChangedWhileItIsConnected)
{
  const auto result = running_->node->set_parameter({"rate", 60.0});
  EXPECT_FALSE(result.successful);
  EXPECT_FALSE(result.reason.empty());
}

TEST_F(FeatureTest, CalibratesEachSensor)
{
  const auto answer = running_->call<Trigger>("calibrate_imu");
  ASSERT_TRUE(answer) << "no answer";
  EXPECT_TRUE(answer->success) << answer->message;
  for (const std::string & name : names_) {
    EXPECT_NE(answer->message.find(name), std::string::npos) << answer->message;
  }
}

TEST_F(FeatureTest, SendsATriggerAndSaysWhen)
{
  std::vector<TimeReference> triggers;
  const auto subscription = running_->subscribe<TimeReference>(
    "trigger", [&triggers](const TimeReference & trigger) { triggers.push_back(trigger); });
  running_->listen(500ms);
  const rclcpp::Time called = running_->node->now();
  const auto answer = running_->call<Trigger>("send_trigger");
  const rclcpp::Time answered = running_->node->now();
  running_->listen(500ms);
  ASSERT_TRUE(answer) << "no answer";
  ASSERT_TRUE(answer->success) << answer->message;
  EXPECT_LT((answered - called).seconds(), 3.0);
  ASSERT_EQ(triggers.size(), 1U);
  EXPECT_EQ(triggers.front().source, "sync_output");
  const rclcpp::Time stamp(triggers.front().header.stamp, called.get_clock_type());
  EXPECT_GT((stamp - called).seconds(), -0.1);
  EXPECT_LT(stamp, answered);
}

TEST_F(FeatureTest, TellsItsStateOnDiagnostics)
{
  const std::string name = running_->node->get_fully_qualified_name();
  std::size_t own = 0;
  for (const DiagnosticArray & message : running_->collect<DiagnosticArray>("/diagnostics", 3s)) {
    for (const DiagnosticStatus & status : message.status) {
      if (status.name == name) {
        ++own;
        EXPECT_NE(status.level, DiagnosticStatus::ERROR) << status.message;
        EXPECT_FALSE(status.values.empty());
      }
    }
  }
  EXPECT_GE(own, 2U);
}

TEST_F(FeatureTest, SendsNothingWhileItIsInactive)
{
  const std::string topic = names_.front() + "/inertial";
  ASSERT_TRUE(running_->change({Transition::TRANSITION_DEACTIVATE}));
  EXPECT_TRUE(running_->collect<InertialSensorArray>(topic, 1s).empty());
  ASSERT_TRUE(running_->change({Transition::TRANSITION_ACTIVATE}));
  EXPECT_FALSE(running_->collect<InertialSensorArray>(topic, 1s).empty());
}

TEST_F(FeatureTest, ConnectsAgainAndSendsAllSensorsTogether)
{
  ASSERT_TRUE(
    running_->change({Transition::TRANSITION_DEACTIVATE, Transition::TRANSITION_CLEANUP}));
  ASSERT_NO_FATAL_FAILURE(setParameter({"publish_together", true}));
  ASSERT_NO_FATAL_FAILURE(setParameter({"publish_pressure", true}));
  ASSERT_TRUE(
    running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
  running_->listen(5s);

  const auto messages = running_->collect<InertialSensorArray>("inertial", 2s);
  ASSERT_GT(static_cast<double>(messages.size()), kEnoughData * 2 * rate_);
  std::size_t complete = 0;
  for (const InertialSensorArray & message : messages) {
    ASSERT_EQ(message.sensors.size(), names_.size());
    const bool is_complete = std::none_of(
      message.sensors.begin(), message.sensors.end(),
      [](const InertialSensor & sensor) { return std::isnan(sensor.linear_acceleration.x); });
    complete += is_complete ? 1U : 0U;
  }
  EXPECT_GT(static_cast<double>(complete), kEnoughData * static_cast<double>(messages.size()));

  const auto pressures = running_->collect<FluidPressure>(names_.front() + "/pressure", 1s);
  ASSERT_FALSE(pressures.empty());
  EXPECT_GT(pressures.back().fluid_pressure, 50000.0);
  EXPECT_LT(pressures.back().fluid_pressure, 110000.0);
}

}  // namespace
}  // namespace xsens_mtw_client_ros2::test

/**
 * @brief Runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest and of ROS.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
