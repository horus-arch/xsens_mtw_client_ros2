/**
 * @file xsens_mtw_node.cpp
 * @brief The node of the Xsens MTw sensors.
 */

#include "xsens_mtw_client_ros2/xsens_mtw_node.hpp"

#include <chrono>
#include <cstddef>
#include <string>

#include "xsens_mtw_client_ros2/diagnostics.hpp"
#include "xsens_mtw_client_ros2/settings.hpp"
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace xsens_mtw_client_ros2
{

namespace mtw = xsens_mtw_client;
using lifecycle_msgs::msg::State;

XsensMtwNode::XsensMtwNode(const rclcpp::NodeOptions & options)
: LifecycleNode("xsens_mtw", options),
  listener_(
    std::make_shared<xsens_mtw::ParamListener>(get_node_parameters_interface(), get_logger())),
  diagnostics_(rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    *this, "/diagnostics", rclcpp::QoS(10)))
{
  change_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changes) { return allowChange(changes); });

  calibrate_service_ = create_service<Trigger>(
    "~/calibrate_imu",
    [this](
      const std::shared_ptr<rclcpp::Service<Trigger>> & /*service*/,
      const std::shared_ptr<rmw_request_id_t> & request_id,
      const std::shared_ptr<Trigger::Request> & /*request*/) { calibrate(request_id); });
  trigger_service_ = create_service<Trigger>(
    "~/send_trigger",
    [this](
      const std::shared_ptr<Trigger::Request> & /*request*/,
      const std::shared_ptr<Trigger::Response> & response) { sendTrigger(*response); });

  client_.onTrigger([this](const mtw::Trigger & trigger) { publisher_->publish(trigger); });
  client_.onError(
    [this](const mtw::Error & error) { RCLCPP_ERROR(get_logger(), "%s", error.message.c_str()); });
  client_.onWarning(
    [this](const std::string & warning) { RCLCPP_WARN(get_logger(), "%s", warning.c_str()); });

  /* Ctrl-C ends the step configure, which can wait long for the sensors. */
  shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() { client_.disconnect(); });
}

XsensMtwNode::~XsensMtwNode()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
  close();
}

/* -- The steps of the lifecycle ---------------------------------------------------------------- */

XsensMtwNode::CallbackReturn XsensMtwNode::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  listener_->refresh_dynamic_parameters(); /* a name that is new in `sensors` gets its block */
  params_ = listener_->get_params();
  findUnknownParameters();

  client_.onData(nullptr);
  client_.onFrame(nullptr);
  if (params_.publish_together) {
    client_.onFrame([this](const mtw::Frame & frame) { publisher_->publish(frame); });
  } else {
    client_.onData([this](const mtw::Sample & sample) { publisher_->publish(sample); });
  }
  publisher_ = std::make_unique<DataPublisher>(*this, params_); /* throws for a wrong name */
  if (const mtw::Error error = client_.connect(settingsOf(params_)); error) {
    RCLCPP_ERROR(get_logger(), "%s", error.message.c_str());
    publisher_.reset();
    return CallbackReturn::FAILURE;
  }

  if (params_.calibrate_imu_at_connect) {
    if (const mtw::Error error = client_.calibrate(); error) {
      RCLCPP_WARN(get_logger(), "%s", error.message.c_str());
    }
  }

  const mtw::StationInfo info = client_.info();
  RCLCPP_INFO(
    get_logger(), "Station %s, firmware %s, measures with %zu sensors at %.0f Hz.",
    info.station.id.c_str(), info.station.firmware.c_str(), info.sensors.size(), params_.rate);
  if (params_.filter == "xsens_human" || params_.filter == "xsens_vru") {
    RCLCPP_INFO(
      get_logger(), "The orientation is from %s, in the library of Xsens %s.",
      params_.filter.c_str(), info.library.c_str());
  }
  return CallbackReturn::SUCCESS;
}

XsensMtwNode::CallbackReturn XsensMtwNode::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  if (client_.startStreaming()) {
    return CallbackReturn::ERROR; /* the station is gone, and the log says so already */
  }
  report_timer_ = create_wall_timer(
    std::chrono::duration<double>(params_.diagnostics_period), [this]() { report(); });
  if (params_.battery_interval > 0.0) {
    askBattery();
    battery_timer_ = create_wall_timer(
      std::chrono::duration<double>(params_.battery_interval), [this]() { askBattery(); });
  }
  return CallbackReturn::SUCCESS;
}

XsensMtwNode::CallbackReturn XsensMtwNode::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  report_timer_.reset();
  battery_timer_.reset();
  if (client_.stopStreaming()) {
    return CallbackReturn::ERROR; /* the station is gone, and the log says so already */
  }
  return CallbackReturn::SUCCESS;
}

XsensMtwNode::CallbackReturn XsensMtwNode::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

XsensMtwNode::CallbackReturn XsensMtwNode::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

XsensMtwNode::CallbackReturn XsensMtwNode::on_error(const rclcpp_lifecycle::State & /*state*/)
{
  close();
  return CallbackReturn::SUCCESS;
}

void XsensMtwNode::close()
{
  report_timer_.reset();
  battery_timer_.reset();
  client_.disconnect(); /* first: its thread uses the publisher, and it ends a calibration */
  if (calibration_.valid()) {
    calibration_.wait();
  }
  publisher_.reset();
  warning_.clear();
}

/* -- Parameters -------------------------------------------------------------------------------- */

rcl_interfaces::msg::SetParametersResult XsensMtwNode::allowChange(
  const std::vector<rclcpp::Parameter> & changes)
{
  rcl_interfaces::msg::SetParametersResult result;
  const auto state = get_current_state().id();
  result.successful =
    state != State::PRIMARY_STATE_INACTIVE && state != State::PRIMARY_STATE_ACTIVE;
  if (!result.successful && !changes.empty()) {
    result.reason = "Only the step configure reads '" + changes.front().get_name() +
                    "': do the step cleanup first, change it, then configure again.";
  }
  return result;
}

void XsensMtwNode::findUnknownParameters()
{
  for (const auto & [name, value] : get_node_parameters_interface()->get_parameter_overrides()) {
    if (!has_parameter(name)) {
      RCLCPP_WARN(
        get_logger(), "The parameter '%s' does nothing: its name is wrong, or not in `sensors`.",
        name.c_str());
    }
  }
}

/* -- The services ------------------------------------------------------------------------------ */

void XsensMtwNode::calibrate(const std::shared_ptr<rmw_request_id_t> & request_id)
{
  const auto answer = [this, request_id](const mtw::Error & error, const std::string & offsets) {
    Trigger::Response response;
    response.success = !error;
    response.message = error ? error.message : offsets;
    calibrate_service_->send_response(*request_id, response);
  };
  if (
    calibration_.valid() &&
    calibration_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    answer({mtw::ErrorCode::CALIBRATING, "A calibration runs already."}, "");
    return;
  }
  calibration_ = std::async(std::launch::async, [this, answer]() {
    const mtw::Error error = client_.calibrate();
    std::string offsets;
    if (!error) {
      const std::vector<mtw::Calibration> all = client_.calibration();
      for (std::size_t i = 0; i < all.size(); ++i) {
        offsets += (i == 0 ? "" : ", ") + params_.sensors[i] + " " + textOf(all[i]);
      }
    }
    answer(error, offsets);
  });
}

void XsensMtwNode::sendTrigger(Trigger::Response & response)
{
  if (get_current_state().id() != State::PRIMARY_STATE_ACTIVE) {
    response.message = "The node is not active, so nobody would hear when the trigger was.";
    return;
  }
  const mtw::Error error = client_.sendTrigger();
  response.success = !error;
  response.message = error ? error.message : "Sent. ~/trigger says when.";
}

/* -- /diagnostics ------------------------------------------------------------------------------ */

void XsensMtwNode::askBattery()
{
  static_cast<void>(client_.askBattery()); /* when the station is gone, report() sees it */
}

void XsensMtwNode::report()
{
  const mtw::Report report = client_.report();
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(statusOf(report, client_.calibration(), params_));
  msg.status.front().name = get_fully_qualified_name();
  msg.status.front().hardware_id = "Awinda station " + client_.info().station.id;
  diagnostics_->publish(msg);

  logChange(report);
  if (report.health == mtw::Health::ERROR) {
    client_.disconnect();
    deactivate(); /* without a connection it ends with an error: then on_error(), unconfigured */
  }
}

void XsensMtwNode::logChange(const mtw::Report & report)
{
  if (report.health == mtw::Health::ERROR) {
    return; /* onError() has written it already */
  }
  const std::string warning = warningOf(report, params_);
  if (warning.empty() && !warning_.empty()) {
    RCLCPP_INFO(get_logger(), "The warning is over.");
  } else if (warning != warning_) {
    RCLCPP_WARN(get_logger(), "%s", warning.c_str());
  }
  warning_ = warning;
}

}  // namespace xsens_mtw_client_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(xsens_mtw_client_ros2::XsensMtwNode)
