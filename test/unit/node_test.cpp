/**
 * @file node_test.cpp
 * @brief The node without a station. A test that configures it always has a wrong parameter: then
 * it stops before it looks for a station, because a real one could be plugged in.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "xsens_mtw_client_ros2/xsens_mtw_node.hpp"
#include <lifecycle_msgs/msg/state.hpp>

namespace xsens_mtw_client_ros2
{
namespace
{

using lifecycle_msgs::msg::State;
using Trigger = std_srvs::srv::Trigger;

/**
 * @brief Makes the node.
 * @param changes Parameters with another value than their default.
 * @return The node.
 */
std::shared_ptr<XsensMtwNode> makeNode(const std::vector<rclcpp::Parameter> & changes = {})
{
  return std::make_shared<XsensMtwNode>(
    rclcpp::NodeOptions().parameter_overrides(changes).use_global_arguments(false));
}

TEST(NodeTest, ConfigureFailsWithoutTheNumberOfASensorAndCanBeTriedAgain)
{
  const auto node = makeNode();
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(node->count_publishers("/xsens_mtw/pelvis/inertial"), 0U) << "no data, no topic";
  }
  EXPECT_EQ(node->shutdown().id(), State::PRIMARY_STATE_FINALIZED);
}

TEST(NodeTest, ANewSensorGetsItsOwnParameters)
{
  const auto node = makeNode();
  const std::vector<std::string> names{"pelvis", "hand"};
  ASSERT_TRUE(node->set_parameter({"sensors", names}).successful);
  node->configure(); /* fails: they have no numbers */
  ASSERT_TRUE(node->has_parameter("hand.id"));
  EXPECT_TRUE(node->set_parameter({"hand.segment", "right_hand"}).successful);
}

TEST(NodeTest, ANameThatCannotBeATopicEndsConfigureAtOnce)
{
  const std::vector<std::string> names{"right leg"};
  const auto node = makeNode({{"sensors", names}});
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(node->shutdown().id(), State::PRIMARY_STATE_FINALIZED);
}

TEST(NodeTest, AWrongValueIsRefused)
{
  EXPECT_ANY_THROW(makeNode({{"filter", "madgwick"}}));
  EXPECT_ANY_THROW(makeNode({{"radio_channel", 26}}));
  EXPECT_ANY_THROW(makeNode({{"pelvis.id", 12345678}})) << "a number without quotes in the file";
  const auto node = makeNode();
  EXPECT_FALSE(node->set_parameter({"filter", "madgwick"}).successful);
  EXPECT_EQ(node->get_parameter("filter").as_string(), "vqf");
}

TEST(NodeTest, EachServiceSaysWhatIsMissing)
{
  const auto node = makeNode();
  const auto caller = std::make_shared<rclcpp::Node>("caller");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(caller);
  for (const std::string name : {"calibrate_imu", "send_trigger"}) {
    const auto client = caller->create_client<Trigger>("/xsens_mtw/" + name);
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5))) << name;
    auto answer = client->async_send_request(std::make_shared<Trigger::Request>());
    ASSERT_EQ(
      executor.spin_until_future_complete(answer, std::chrono::seconds(5)),
      rclcpp::FutureReturnCode::SUCCESS)
      << name;
    const auto response = answer.get();
    EXPECT_FALSE(response->success) << name;
    EXPECT_FALSE(response->message.empty()) << name;
  }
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
