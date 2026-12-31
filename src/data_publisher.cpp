/**
 * @file data_publisher.cpp
 * @brief Publishes what the sensors measure.
 */

#include "xsens_mtw_client_ros2/data_publisher.hpp"

#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace xsens_mtw_client_ros2
{

namespace mtw = xsens_mtw_client;

namespace
{

constexpr std::size_t kDepth = 10;         /**< messages that a topic keeps for a slow listener */
constexpr mtw::Clock::time_point kNever{}; /**< there is no orientation */

/**
 * @brief Copies three values.
 * @param from The values.
 * @param to Gets them.
 */
void copy(const mtw::Vector3 & from, geometry_msgs::msg::Vector3 & to)
{
  to.x = from[0];
  to.y = from[1];
  to.z = from[2];
}

/**
 * @brief Copies the values of a sample.
 * @param from The sample.
 * @param to Gets them.
 */
void copy(const mtw::Sample & from, human_msgs::msg::InertialSensor & to)
{
  to.orientation.w = from.orientation[0];
  to.orientation.x = from.orientation[1];
  to.orientation.y = from.orientation[2];
  to.orientation.z = from.orientation[3];
  copy(from.angular_velocity, to.angular_velocity);
  copy(from.acceleration, to.linear_acceleration);
  copy(from.magnetic_field, to.magnetic_field);
}

}  // namespace

DataPublisher::DataPublisher(
  rclcpp_lifecycle::LifecycleNode & node, const xsens_mtw::Params & params)
: node_(node), starts_(params.sensors.size())
{
  const auto topic = [&node](const std::string & name, auto & publisher) {
    using Message = typename std::decay_t<decltype(*publisher)>::ROSMessageType;
    publisher = rclcpp::create_publisher<Message>(node, "~/" + name, rclcpp::QoS(kDepth));
  };
  for (const std::string & name : params.sensors) {
    const auto & sensor = params.sensors_map.at(name);
    InertialSensor & empty = empty_.emplace_back();
    copy(mtw::Sample{}, empty);
    empty.name = name;
    empty.segment.name = sensor.segment.empty() ? name : sensor.segment;
    empty.header.frame_id =
      sensor.frame.empty() ? std::string(node.get_name()) + "_" + name : sensor.frame;
    if (!params.publish_together) {
      topic(name + "/inertial", inertial_.emplace_back());
    }
    if (params.publish_pressure) {
      topic(name + "/pressure", pressure_.emplace_back());
    }
  }
  if (params.publish_together) {
    topic("inertial", inertial_.emplace_back());
  }
  const bool can_send =
    params.sync_output_1.event == "request" || params.sync_output_2.event == "request";
  if (params.sync_input.use_1 || params.sync_input.use_2 || can_send) {
    topic("trigger", triggers_);
  }
}

void DataPublisher::publish(const mtw::Sample & sample)
{
  InertialSensorArray msg;
  msg.sensors.push_back(inertialOf(sample));
  msg.header.stamp = msg.sensors.front().header.stamp;
  auto & publisher = inertial_.at(sample.sensor);
  if (isNewStart(sample)) {
    renew(publisher);
  }
  publisher->publish(msg);
  publishPressure(sample);
}

void DataPublisher::publish(const mtw::Frame & frame)
{
  InertialSensorArray msg;
  msg.header.stamp = stampOf(frame.time);
  msg.sensors = empty_;
  bool is_new = false;
  for (std::size_t i = 0; i < msg.sensors.size(); ++i) {
    if (const std::optional<mtw::Sample> & sample = frame.sensors.at(i); sample) {
      msg.sensors[i] = inertialOf(*sample);
      is_new = isNewStart(*sample) || is_new;
      publishPressure(*sample);
    } else {
      msg.sensors[i].header.stamp = msg.header.stamp;
    }
  }
  if (is_new) {
    renew(inertial_.front());
  }
  inertial_.front()->publish(msg);
}

void DataPublisher::publish(const mtw::Trigger & trigger)
{
  TimeReference msg;
  msg.header.stamp = stampOf(trigger.time);
  msg.source = "sync_output";
  if (trigger.input > 0) {
    msg.source =
      "sync_input_" + std::to_string(trigger.input) + (trigger.is_rising ? "_rising" : "_falling");
  }
  triggers_->publish(msg);
}

bool DataPublisher::isNewStart(const mtw::Sample & sample)
{
  mtw::Clock::time_point & start = starts_.at(sample.sensor);
  if (sample.start == kNever || sample.start == start) { /* never: it has no values */
    return false;
  }
  return std::exchange(start, sample.start) != kNever;
}

void DataPublisher::renew(rclcpp::Publisher<InertialSensorArray>::SharedPtr & publisher)
{
  const std::string topic = publisher->get_topic_name();
  publisher.reset();
  publisher = rclcpp::create_publisher<InertialSensorArray>(node_, topic, rclcpp::QoS(kDepth));
}

DataPublisher::InertialSensor DataPublisher::inertialOf(const mtw::Sample & sample) const
{
  InertialSensor msg = empty_.at(sample.sensor);
  msg.header.stamp = stampOf(sample.time);
  copy(sample, msg);
  return msg;
}

void DataPublisher::publishPressure(const mtw::Sample & sample)
{
  if (pressure_.empty() || std::isnan(sample.pressure)) { /* at 100 Hz not each sample has one */
    return;
  }
  FluidPressure msg;
  msg.header.stamp = stampOf(sample.time);
  msg.header.frame_id = empty_.at(sample.sensor).header.frame_id;
  msg.fluid_pressure = sample.pressure;
  pressure_.at(sample.sensor)->publish(msg);
}

rclcpp::Time DataPublisher::stampOf(mtw::Clock::time_point time) const
{
  /* The library has a clock that never jumps, ROS has another one: take how long ago it was. */
  return node_.now() - rclcpp::Duration(mtw::Clock::now() - time);
}

}  // namespace xsens_mtw_client_ros2
