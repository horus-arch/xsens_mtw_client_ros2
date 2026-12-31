/**
 * @file diagnostics.cpp
 * @brief Writes how well the sensors work, for a person and for /diagnostics.
 */

#include "xsens_mtw_client_ros2/diagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <sstream>

#include <diagnostic_msgs/msg/key_value.hpp>

namespace xsens_mtw_client_ros2
{

namespace mtw = xsens_mtw_client;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

constexpr double kDegrees = 180.0 / M_PI; /**< in one rad */

/**
 * @brief Finds the level of the status.
 * @param health How well it works.
 * @return OK, WARN or ERROR.
 */
std::uint8_t levelOf(mtw::Health health)
{
  if (health == mtw::Health::GOOD) {
    return DiagnosticStatus::OK;
  }
  return health == mtw::Health::WARNING ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
}

/**
 * @brief Writes a number.
 * @param value The number.
 * @param decimals How many decimals.
 * @return The number, or "not known" for NaN.
 */
std::string numberOf(double value, int decimals)
{
  if (std::isnan(value)) {
    return "not known";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(decimals) << value;
  return text.str();
}

/**
 * @brief Lists the sensors that something is true for.
 * @param report Has the sensors.
 * @param is_one Says if it is true for a sensor.
 * @return Their names, or nothing.
 */
template <typename Condition>
std::string namesOf(const mtw::Report & report, Condition is_one)
{
  std::string names;
  for (const mtw::SensorReport & sensor : report.sensors) {
    if (is_one(sensor)) {
      names += (names.empty() ? "" : ", ") + sensor.name;
    }
  }
  return names;
}

/**
 * @brief Finds the sensors with too little data or battery.
 * @param report The report.
 * @param params The parameters: rate, low_data and low_battery.
 * @return One or two sentences, or nothing.
 */
std::string warningsOf(const mtw::Report & report, const xsens_mtw::Params & params)
{
  std::string text;
  const std::string slow = namesOf(report, [&params](const mtw::SensorReport & sensor) {
    return sensor.is_connected && sensor.rate < params.low_data * params.rate;
  });
  if (!slow.empty()) {
    text += " Less than " + numberOf(100.0 * params.low_data, 0) +
            " % of the data arrives, the calibration may be wrong: " + slow + ".";
  }
  const std::string empty = namesOf(report, [&params](const mtw::SensorReport & sensor) {
    return sensor.battery < params.low_battery; /* never true for NaN */
  });
  if (!empty.empty()) {
    text += " The battery is low: " + empty + ".";
  }
  return text;
}

}  // namespace

std::string warningOf(const mtw::Report & report, const xsens_mtw::Params & params)
{
  const std::string text = report.warning + warningsOf(report, params);
  return text.substr(std::min(text.find_first_not_of(' '), text.size()));
}

DiagnosticStatus statusOf(
  const mtw::Report & report, const std::vector<mtw::Calibration> & calibration,
  const xsens_mtw::Params & params)
{
  DiagnosticStatus status;
  status.level = levelOf(report.health);
  status.message = report.message;
  if (const std::string warnings = warningsOf(report, params); !warnings.empty()) {
    status.level = std::max(status.level, DiagnosticStatus::WARN);
    status.message += warnings;
  }
  const auto add = [&status](const std::string & key, const std::string & value) {
    auto & pair = status.values.emplace_back();
    pair.key = key;
    pair.value = value;
  };
  add("rate [Hz]", numberOf(report.rate, 1));
  add("packets thrown away", std::to_string(report.dropped));
  add("errors while publishing", std::to_string(report.callback_errors));
  if (!report.callback_error.empty()) {
    add("last error while publishing", report.callback_error);
  }

  for (std::size_t i = 0; i < report.sensors.size(); ++i) {
    const mtw::SensorReport & sensor = report.sensors[i];
    const std::string name = sensor.name + ": ";
    add(name + "id", sensor.id);
    add(name + "state", sensor.is_connected ? "sends" : "silent");
    add(name + "rate [Hz]", numberOf(sensor.rate, 1));
    add(name + "last sample [s ago]", numberOf(sensor.age, 2));
    add(name + "battery [%]", numberOf(100.0 * sensor.battery, 0));
    add(name + "radio signal [dBm]", numberOf(sensor.radio_strength, 0));
    add(name + "samples", std::to_string(sensor.received));
    add(name + "samples at the end of the range", std::to_string(sensor.clipped));
    if (i < calibration.size()) {
      add(name + "calibration of the gyroscope", textOf(calibration[i]));
    }
  }
  return status;
}

std::string textOf(const mtw::Calibration & calibration)
{
  if (!calibration.is_done) {
    return "not calibrated";
  }
  std::string text;
  for (const double offset : calibration.offset) {
    text += numberOf(offset * kDegrees, 2) + " ";
  }
  return text + "deg/s";
}

}  // namespace xsens_mtw_client_ros2
