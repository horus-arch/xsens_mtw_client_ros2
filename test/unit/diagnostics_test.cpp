/**
 * @file diagnostics_test.cpp
 * @brief What a person reads on /diagnostics.
 */

#include "xsens_mtw_client_ros2/diagnostics.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <map>
#include <string>
#include <utility>

namespace xsens_mtw_client_ros2
{
namespace
{

namespace mtw = xsens_mtw_client;
using diagnostic_msgs::msg::DiagnosticStatus;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< not known */

TEST(DiagnosticsTest, SaysHowEachSensorIs)
{
  mtw::Report report;
  report.health = mtw::Health::WARNING;
  report.message = "100 Hz. A callback is too slow, packets are lost.";
  report.rate = 99.96;
  mtw::SensorReport & pelvis = report.sensors.emplace_back();
  pelvis.name = "pelvis";
  pelvis.id = "00B4A1C2";
  pelvis.is_connected = true;
  pelvis.rate = 99.96;
  pelvis.battery = 0.52;
  pelvis.received = 3;
  mtw::Calibration calibration;
  calibration.is_done = true;
  calibration.offset = {0.01, -0.02, 0.0};

  const DiagnosticStatus status = statusOf(report, {calibration}, xsens_mtw::Params());
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, report.message);
  std::map<std::string, std::string> values;
  for (const auto & pair : status.values) {
    values[pair.key] = pair.value;
  }
  EXPECT_EQ(values.size(), status.values.size()) << "each name is there once";
  EXPECT_EQ(values["rate [Hz]"], "100.0");
  EXPECT_EQ(values["pelvis: state"], "sends");
  EXPECT_EQ(values["pelvis: battery [%]"], "52");
  EXPECT_EQ(values["pelvis: samples"], "3");
  EXPECT_EQ(values["pelvis: radio signal [dBm]"], "not known");
  EXPECT_EQ(values["pelvis: calibration of the gyroscope"], "0.57 -1.15 0.00 deg/s");
}

TEST(DiagnosticsTest, TheLevelIsThatOfTheLibrary)
{
  mtw::Report report;
  EXPECT_EQ(statusOf(report, {}, xsens_mtw::Params()).level, DiagnosticStatus::ERROR);
  report.health = mtw::Health::GOOD;
  EXPECT_EQ(statusOf(report, {}, xsens_mtw::Params()).level, DiagnosticStatus::OK);
  EXPECT_EQ(textOf(mtw::Calibration{}), "not calibrated");
}

TEST(DiagnosticsTest, WarnsOfLittleDataAndOfALowBattery)
{
  mtw::Report report;
  report.health = mtw::Health::GOOD;
  report.message = "79 Hz.";
  mtw::SensorReport & foot = report.sensors.emplace_back();
  foot.name = "foot";
  foot.is_connected = true;
  foot.rate = 79.0;
  foot.battery = 0.14;
  xsens_mtw::Params params;
  params.rate = 100.0;

  DiagnosticStatus status = statusOf(report, {}, params);
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    status.message,
    "79 Hz. Less than 80 % of the data arrives, the calibration may be wrong: foot. The battery is "
    "low: foot.");
  EXPECT_EQ("79 Hz. " + warningOf(report, params), status.message);
  report.warning = "Not calibrated: foot.";
  EXPECT_EQ(warningOf(report, params).rfind("Not calibrated: foot. Less than", 0), 0U);
  report.warning.clear();

  params.low_data = 0.7;
  params.low_battery = 0.1;
  status = statusOf(report, {}, params);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "79 Hz.");
  EXPECT_EQ(warningOf(report, params), "");
}

}  // namespace
}  // namespace xsens_mtw_client_ros2

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
