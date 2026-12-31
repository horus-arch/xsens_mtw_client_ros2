/**
 * @file xsens_mtw_node.hpp
 * @brief The node of the Xsens MTw sensors.
 */

#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <vector>

#include "xsens_mtw_client_ros2/data_publisher.hpp"
#include "xsens_mtw_client_ros2/xsens_mtw_parameters.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <xsens_mtw_client/client.hpp>

namespace xsens_mtw_client_ros2
{

/**
 * @brief A lifecycle node around the library: configure connects, activate turns the data on,
 * deactivate turns it off, cleanup disconnects.
 *
 * Threads: ROS calls the steps, the services and the timer one after the other. The library calls
 * back on a thread of its own, which publishes the data. A calibration waits on a third one, so
 * that the node goes on meanwhile.
 */
class XsensMtwNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Makes the node, its parameters and its services. It does not look for the station yet.
   * @param options Options of the node.
   */
  explicit XsensMtwNode(const rclcpp::NodeOptions & options);

  /** @brief Disconnects. */
  ~XsensMtwNode() override;

  XsensMtwNode(const XsensMtwNode &) = delete;
  XsensMtwNode & operator=(const XsensMtwNode &) = delete;
  XsensMtwNode(XsensMtwNode &&) = delete;
  XsensMtwNode & operator=(XsensMtwNode &&) = delete;

  /**
   * @brief Reads the parameters, opens the station, waits for the sensors and starts to measure.
   * @return FAILURE when something is missing: the log says what. It can be tried again.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data on.
   * @return ERROR when the station is gone: then on_error() closes it.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Turns the data off. The sensors go on measuring, so their orientation stays right.
   * @return ERROR when the station is gone: then on_error() closes it.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops the sensors and closes the station. */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /** @brief Stops the sensors and closes the station, whatever the state is. */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  /** @brief Closes the station after an error: then the node can be configured again. */
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  using Trigger = std_srvs::srv::Trigger;

  /**
   * @brief Refuses a change of a parameter while the node is connected: it would do nothing.
   * @param changes The parameters that somebody wants to change.
   * @return Yes, or no and what to do first.
   */
  [[nodiscard]] rcl_interfaces::msg::SetParametersResult allowChange(
    const std::vector<rclcpp::Parameter> & changes);

  /** @brief Warns about names in the parameter file that the node does not have. */
  void findUnknownParameters();

  /** @brief Ends all that runs, and closes the station. */
  void close();

  /**
   * @brief The service ~/calibrate_imu. It answers when the measurement is done, and the node goes on
   * meanwhile.
   * @param request_id Who asks.
   */
  void calibrate(const std::shared_ptr<rmw_request_id_t> & request_id);

  /**
   * @brief The service ~/send_trigger. ~/trigger says when the pulse was, before the answer.
   * @param response Gets if it worked, and why not.
   */
  void sendTrigger(Trigger::Response & response);

  /** @brief Asks the sensors for their battery, each battery_interval. */
  void askBattery();

  /** @brief Publishes how the sensors work, and leaves active when something critical is lost. */
  void report();

  /**
   * @brief Writes a new warning into the log, or that it is over.
   * @param report How the sensors work.
   */
  void logChange(const xsens_mtw_client::Report & report);

  /* -- Parameters ------------------------------ */
  std::shared_ptr<xsens_mtw::ParamListener> listener_; /**< the parameters, as they are now */
  xsens_mtw::Params params_;                           /**< as the last configure has read them */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    change_handle_; /**< asks allowChange() */

  /* -- ROS ------------------------------------- */
  std::unique_ptr<DataPublisher> publisher_; /**< the data, from configure to cleanup */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr report_timer_;  /**< calls report() while active */
  rclcpp::TimerBase::SharedPtr battery_timer_; /**< calls askBattery() while active */
  rclcpp::Service<Trigger>::SharedPtr calibrate_service_;
  rclcpp::Service<Trigger>::SharedPtr trigger_service_;
  rclcpp::PreShutdownCallbackHandle shutdown_handle_;

  /* -- Sensors --------------------------------- */
  std::string warning_;             /**< the last one that is in the log */
  std::future<void> calibration_;   /**< the thread of calibrate() */
  xsens_mtw_client::Client client_; /**< the last member: its thread uses the others */
};

}  // namespace xsens_mtw_client_ros2
