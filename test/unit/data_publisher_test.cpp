/**
 * @file data_publisher_test.cpp
 * @brief What arrives on the topics.
 */

#include "xsens_mtw_client_ros2/data_publisher.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace xsens_mtw_client_ros2
{
namespace
{

namespace mtw = xsens_mtw_client;
using human_msgs::msg::InertialSensorArray;
using sensor_msgs::msg::FluidPressure;
using sensor_msgs::msg::TimeReference;

/** @brief A node with two sensors, and somebody who listens to its topics. */
class DataPublisherTest : public testing::Test
{
protected:
  /**
   * @brief Makes the publisher.
   * @param changes More parameters with another value than their default.
   */
  void make(std::vector<rclcpp::Parameter> changes = {})
  {
    changes.emplace_back("sensors", std::vector<std::string>{"pelvis", "shank"});
    changes.emplace_back("shank.segment", "right_lower_leg");
    changes.emplace_back("shank.frame", "my_shank");
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "xsens_mtw", rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
    publisher_ =
      std::make_unique<DataPublisher>(*node_, xsens_mtw::ParamListener(node_).get_params());
    executor_.add_node(node_->get_node_base_interface());
  }

  /**
   * @brief Listens to a topic.
   * @tparam Message Its type.
   * @param topic Its name.
   * @return Where the messages go.
   */
  template <typename Message>
  std::shared_ptr<std::vector<Message>> listen(const std::string & topic)
  {
    auto messages = std::make_shared<std::vector<Message>>();
    subscriptions_.push_back(node_->create_subscription<Message>(
      topic, 10, [messages](const Message & message) { messages->push_back(message); }));
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (node_->count_publishers(topic) == 0 && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return messages;
  }

  /**
   * @brief Waits until a message has arrived.
   * @param messages Where the messages go.
   * @return The first one.
   */
  template <typename Message>
  Message first(const std::shared_ptr<std::vector<Message>> & messages)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (messages->empty() && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return messages->empty() ? Message() : messages->front();
  }

  /**
   * @brief Makes a sample that was measured 200 ms ago.
   * @param sensor Whose it is.
   * @return The sample.
   */
  static mtw::Sample sample(std::size_t sensor)
  {
    mtw::Sample sample;
    sample.sensor = sensor;
    sample.time = mtw::Clock::now() - std::chrono::milliseconds(200);
    sample.acceleration = {0.1, 0.2, 9.8};
    sample.angular_velocity = {1.0, 2.0, 3.0};
    sample.orientation = {0.5, 0.1, 0.2, 0.3};
    sample.pressure = 101300.0;
    return sample;
  }

  /**
   * @brief Says how old a message is.
   * @param header Its header.
   * @return Its age [s].
   */
  double ageOf(const std_msgs::msg::Header & header)
  {
    return (node_->now() - rclcpp::Time(header.stamp)).seconds();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;          /**< the node */
  std::unique_ptr<DataPublisher> publisher_;                       /**< what is tested */
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_; /**< who listens */
  rclcpp::executors::SingleThreadedExecutor executor_;             /**< runs them */
};

TEST_F(DataPublisherTest, EachSensorHasItsOwnTopic)
{
  make();
  const auto pelvis = listen<InertialSensorArray>("/xsens_mtw/pelvis/inertial");
  const auto shank = listen<InertialSensorArray>("/xsens_mtw/shank/inertial");
  publisher_->publish(sample(1));
  const InertialSensorArray msg = first(shank);
  ASSERT_EQ(msg.sensors.size(), 1U);
  EXPECT_TRUE(pelvis->empty()) << "nobody waits for the other sensor";
  EXPECT_EQ(node_->count_publishers("/xsens_mtw/inertial"), 0U);
  EXPECT_EQ(node_->count_publishers("/xsens_mtw/pelvis/pressure"), 0U);
  EXPECT_EQ(node_->count_publishers("/xsens_mtw/trigger"), 0U);

  const auto & sensor = msg.sensors[0];
  EXPECT_EQ(sensor.name, "shank");
  EXPECT_EQ(sensor.segment.name, human_msgs::msg::Segment::RIGHT_LOWER_LEG);
  EXPECT_EQ(sensor.header.frame_id, "my_shank");
  EXPECT_EQ(sensor.header.stamp, msg.header.stamp);
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15) << "the time of the measurement, not of the message";
  EXPECT_DOUBLE_EQ(sensor.orientation.w, 0.5);
  EXPECT_DOUBLE_EQ(sensor.orientation.x, 0.1);
  EXPECT_DOUBLE_EQ(sensor.orientation.z, 0.3);
  EXPECT_DOUBLE_EQ(sensor.angular_velocity.y, 2.0);
  EXPECT_DOUBLE_EQ(sensor.linear_acceleration.z, 9.8);
  EXPECT_TRUE(std::isnan(sensor.magnetic_field.x)) << "its unit is not known";
}

TEST_F(DataPublisherTest, ANewOrientationComesFromANewPublisher)
{
  for (const bool together : {false, true}) {
    make({{"publish_together", together}});
    const auto messages =
      listen<InertialSensorArray>(together ? "/xsens_mtw/inertial" : "/xsens_mtw/shank/inertial");
    const auto publisher = [&]() {
      return node_->get_publishers_info_by_topic(subscriptions_.back()->get_topic_name())
        .at(0)
        .endpoint_gid();
    };
    const auto send = [&](mtw::Clock::time_point start) {
      mtw::Sample next = sample(1);
      next.start = start;
      if (together) {
        mtw::Frame frame;
        frame.time = next.time;
        frame.sensors = {std::nullopt, next};
        publisher_->publish(frame);
      } else {
        publisher_->publish(next);
      }
    };
    const auto before = publisher();
    send(mtw::Clock::time_point(std::chrono::seconds(1)));
    send({}); /* without values */
    send(mtw::Clock::time_point(std::chrono::seconds(1)));
    EXPECT_EQ(publisher(), before);
    send(mtw::Clock::time_point(std::chrono::seconds(2)));
    EXPECT_NE(publisher(), before);
    executor_.remove_node(node_->get_node_base_interface());
    subscriptions_.clear();
    publisher_.reset();
    node_.reset();
  }
}

TEST_F(DataPublisherTest, ANameIsEnoughForTheSegmentAndTheFrame)
{
  make();
  const auto pelvis = listen<InertialSensorArray>("/xsens_mtw/pelvis/inertial");
  publisher_->publish(sample(0));
  const InertialSensorArray msg = first(pelvis);
  ASSERT_EQ(msg.sensors.size(), 1U);
  EXPECT_EQ(msg.sensors[0].segment.name, "pelvis");
  EXPECT_EQ(msg.sensors[0].header.frame_id, "xsens_mtw_pelvis") << "not the frame of the body";
}

TEST_F(DataPublisherTest, TogetherThereIsOneMessageAndAMissingSensorIsNaN)
{
  make({{"publish_together", true}});
  const auto all = listen<InertialSensorArray>("/xsens_mtw/inertial");
  EXPECT_EQ(node_->count_publishers("/xsens_mtw/pelvis/inertial"), 0U);
  mtw::Frame frame;
  frame.sensors.resize(2);
  frame.sensors[1] = sample(1);
  frame.time = frame.sensors[1]->time;
  publisher_->publish(frame);
  const InertialSensorArray msg = first(all);
  ASSERT_EQ(msg.sensors.size(), 2U);
  EXPECT_EQ(msg.sensors[0].name, "pelvis");
  EXPECT_TRUE(std::isnan(msg.sensors[0].orientation.w));
  EXPECT_TRUE(std::isnan(msg.sensors[0].linear_acceleration.z));
  EXPECT_EQ(msg.sensors[0].header.stamp, msg.header.stamp);
  EXPECT_EQ(msg.sensors[1].name, "shank");
  EXPECT_DOUBLE_EQ(msg.sensors[1].orientation.w, 0.5);
}

TEST_F(DataPublisherTest, ThePressureIsThereWhenItIsWanted)
{
  make({{"publish_pressure", true}});
  const auto pressure = listen<FluidPressure>("/xsens_mtw/shank/pressure");
  publisher_->publish(sample(1));
  const FluidPressure msg = first(pressure);
  EXPECT_DOUBLE_EQ(msg.fluid_pressure, 101300.0);
  EXPECT_EQ(msg.header.frame_id, "my_shank");
}

TEST_F(DataPublisherTest, ATriggerSaysWhichInputAndWhen)
{
  make({{"sync_input.use_2", true}});
  const auto triggers = listen<TimeReference>("/xsens_mtw/trigger");
  mtw::Trigger trigger;
  trigger.time = mtw::Clock::now() - std::chrono::milliseconds(200);
  trigger.input = 2;
  trigger.is_rising = true;
  publisher_->publish(trigger);
  const TimeReference msg = first(triggers);
  EXPECT_EQ(msg.source, "sync_input_2_rising");
  EXPECT_NEAR(ageOf(msg.header), 0.2, 0.15);
}

TEST_F(DataPublisherTest, ATriggerThatWasSentSaysSo)
{
  make({{"sync_output_1.event", "request"}});
  const auto triggers = listen<TimeReference>("/xsens_mtw/trigger");
  mtw::Trigger trigger;
  trigger.time = mtw::Clock::now();
  publisher_->publish(trigger);
  EXPECT_EQ(first(triggers).source, "sync_output");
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
