/**
 * @file diagnostics.hpp
 * @brief Writes how well the sensors work, for a person and for /diagnostics.
 */

#pragma once

#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <xsens_mtw_client/types.hpp>
#include <xsens_mtw_client_ros2/xsens_mtw_parameters.hpp>

namespace xsens_mtw_client_ros2
{

/**
 * @brief Writes the report of the library as a status of ROS, with the warnings of the node.
 * @param report The report.
 * @param calibration The offset of each gyroscope, in the same order.
 * @param params The parameters: rate, low_data and low_battery.
 * @return The status; its name and its hardware_id are for the node.
 */
[[nodiscard]] diagnostic_msgs::msg::DiagnosticStatus statusOf(
  const xsens_mtw_client::Report & report,
  const std::vector<xsens_mtw_client::Calibration> & calibration, const xsens_mtw::Params & params);

/**
 * @brief Writes what a person should look at.
 * @param report The report.
 * @param params The parameters: rate, low_data and low_battery.
 * @return The warnings of the library and of the node, or nothing.
 */
[[nodiscard]] std::string warningOf(
  const xsens_mtw_client::Report & report, const xsens_mtw::Params & params);

/**
 * @brief Writes the offset of one gyroscope.
 * @param calibration The offset.
 * @return As "0.52 -0.31 0.10 deg/s", or "not calibrated".
 */
[[nodiscard]] std::string textOf(const xsens_mtw_client::Calibration & calibration);

}  // namespace xsens_mtw_client_ros2
