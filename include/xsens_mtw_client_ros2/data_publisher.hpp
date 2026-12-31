/**
 * @file data_publisher.hpp
 * @brief Publishes what the sensors measure.
 */

#pragma once

#include <vector>

#include "xsens_mtw_client_ros2/xsens_mtw_parameters.hpp"
#include <human_msgs/msg/inertial_sensor_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <xsens_mtw_client/types.hpp>

namespace xsens_mtw_client_ros2
{

/**
 * @brief The topics with the data, and the messages on them. It calculates nothing.
 *
 * These are plain publishers, not those of a lifecycle node: the library sends data only between
 * activate and deactivate.
 */
class DataPublisher
{
public:
  /**
   * @brief Makes the topics.
   * @param node The node that they belong to.
   * @param params Its parameters.
   */
  DataPublisher(rclcpp_lifecycle::LifecycleNode & node, const xsens_mtw::Params & params);

  /**
   * @brief Publishes one sensor on its own topic.
   * @param sample What it measured.
   */
  void publish(const xsens_mtw_client::Sample & sample);

  /**
   * @brief Publishes all sensors in one message. The values of a sensor that is missing are NaN.
   * @param frame What they measured.
   */
  void publish(const xsens_mtw_client::Frame & frame);

  /**
   * @brief Publishes what happened on a sync input, or the pulse of ~/send_trigger.
   * @param trigger What happened.
   */
  void publish(const xsens_mtw_client::Trigger & trigger);

private:
  using InertialSensor = human_msgs::msg::InertialSensor;
  using InertialSensorArray = human_msgs::msg::InertialSensorArray;
  using FluidPressure = sensor_msgs::msg::FluidPressure;
  using TimeReference = sensor_msgs::msg::TimeReference;

  /**
   * @brief Looks if the orientation of a sensor began again, as after a calibration.
   * @param sample What it measured.
   * @return True when it did: then the topic needs a new publisher, so that listeners notice it.
   */
  [[nodiscard]] bool isNewStart(const xsens_mtw_client::Sample & sample);

  /**
   * @brief Makes a new publisher for a topic of the sensors.
   * @param publisher The old one, and then the new one.
   */
  void renew(rclcpp::Publisher<InertialSensorArray>::SharedPtr & publisher);

  /**
   * @brief Writes one sensor.
   * @param sample What it measured.
   * @return Its part of a message.
   */
  [[nodiscard]] InertialSensor inertialOf(const xsens_mtw_client::Sample & sample) const;

  /**
   * @brief Publishes the pressure of the air at a sensor, when somebody wants it.
   * @param sample What it measured.
   */
  void publishPressure(const xsens_mtw_client::Sample & sample);

  /**
   * @brief Brings a time of the library to the clock of ROS.
   * @param time The time.
   * @return The same time for a header.
   */
  [[nodiscard]] rclcpp::Time stampOf(xsens_mtw_client::Clock::time_point time) const;

  rclcpp_lifecycle::LifecycleNode & node_;
  std::vector<InertialSensor> empty_; /**< each sensor with its names, and with NaN as values */
  std::vector<xsens_mtw_client::Clock::time_point>
    starts_; /**< Inertial::start of each sensor, or zero before the first one */

  std::vector<rclcpp::Publisher<InertialSensorArray>::SharedPtr>
    inertial_; /**< one for each sensor, or one for all */
  std::vector<rclcpp::Publisher<FluidPressure>::SharedPtr>
    pressure_;                                           /**< for each sensor, or none */
  rclcpp::Publisher<TimeReference>::SharedPtr triggers_; /**< empty: no sync is used */
};

}  // namespace xsens_mtw_client_ros2
