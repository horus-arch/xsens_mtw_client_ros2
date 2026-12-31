/**
 * @file settings.cpp
 * @brief From the parameters of the node to the settings of the library.
 */

#include "xsens_mtw_client_ros2/settings.hpp"

#include <chrono>
#include <cmath>
#include <string>

namespace xsens_mtw_client_ros2
{

namespace mtw = xsens_mtw_client;

namespace
{

/**
 * @brief Turns a time of the parameters into one of the library.
 * @tparam Duration The unit of the library.
 * @param seconds The time [s].
 * @return The time, rounded to that unit.
 */
template <typename Duration>
Duration timeOf(double seconds)
{
  return std::chrono::round<Duration>(std::chrono::duration<double>(seconds));
}

/**
 * @brief Finds a filter. The parameter library lets only these names through, also below.
 * @param name Its name in the parameters.
 * @return The filter.
 */
mtw::Filter filterOf(const std::string & name)
{
  if (name == "xsens_human") {
    return mtw::Filter::XSENS_HUMAN;
  }
  if (name == "xsens_vru") {
    return mtw::Filter::XSENS_VRU;
  }
  if (name == "none") {
    return mtw::Filter::NONE;
  }
  return name == "complementary" ? mtw::Filter::COMPLEMENTARY : mtw::Filter::VQF;
}

/**
 * @brief Finds the change of a sync input that counts.
 * @param name Its name in the parameters.
 * @return The change.
 */
mtw::SyncEdge edgeOf(const std::string & name)
{
  if (name == "both") {
    return mtw::SyncEdge::BOTH;
  }
  return name == "falling" ? mtw::SyncEdge::FALLING : mtw::SyncEdge::RISING;
}

/**
 * @brief Finds the event of a sync output.
 * @param name Its name in the parameters.
 * @return The event.
 */
mtw::SyncEvent eventOf(const std::string & name)
{
  if (name == "request") {
    return mtw::SyncEvent::REQUEST;
  }
  if (name == "sample") {
    return mtw::SyncEvent::SAMPLE;
  }
  return name == "ready" ? mtw::SyncEvent::READY : mtw::SyncEvent::NONE;
}

/**
 * @brief Writes the settings of one sync output.
 * @tparam Output The type of its parameters: each output has its own.
 * @param params Its parameters.
 * @return Its settings.
 */
template <typename Output>
mtw::SyncOutputSettings outputOf(const Output & params)
{
  mtw::SyncOutputSettings output;
  output.event = eventOf(params.event);
  output.is_falling = params.is_falling;
  output.pulse = timeOf<std::chrono::microseconds>(params.pulse);
  return output;
}

}  // namespace

mtw::Settings settingsOf(const xsens_mtw::Params & params)
{
  using std::chrono::milliseconds;
  mtw::Settings settings; /* what is not a parameter keeps the default of the library */
  for (const std::string & name : params.sensors) {
    mtw::SensorSettings & sensor = settings.sensors.emplace_back();
    sensor.name = name;
    sensor.id = params.sensors_map.at(name).id;
  }
  settings.rate = static_cast<int>(std::lround(params.rate));

  settings.station = params.station;
  settings.radio_channel = static_cast<int>(params.radio_channel);
  settings.only_listed = params.only_listed;
  settings.connect_timeout = timeOf<milliseconds>(params.connect_timeout);
  settings.lost_timeout = timeOf<milliseconds>(params.lost_timeout);
  settings.critical = params.critical;
  settings.time_source =
    params.time_source == "arrival" ? mtw::TimeSource::ARRIVAL : mtw::TimeSource::ESTIMATE;
  settings.magnetic_unit = params.magnetic_unit;

  settings.filter = filterOf(params.filter);
  settings.magnetometer = params.magnetometer;

  settings.calibration_duration = timeOf<milliseconds>(params.calibration_duration);

  settings.sync.input.use_1 = params.sync_input.use_1;
  settings.sync.input.use_2 = params.sync_input.use_2;
  settings.sync.input.edge = edgeOf(params.sync_input.edge);
  settings.sync.output_1 = outputOf(params.sync_output_1);
  settings.sync.output_2 = outputOf(params.sync_output_2);
  return settings;
}

}  // namespace xsens_mtw_client_ros2
