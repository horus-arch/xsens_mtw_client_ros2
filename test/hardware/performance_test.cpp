/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the messages of the node come, with a real station.
 *
 *   ros2 run xsens_mtw_client_ros2 performance_test --ros-args --params-file my_sensors.yaml
 *     --seconds 300          for longer than 30 s
 *     --save /tmp/results    another folder than performance_results
 *
 * The way of a sample has two layers here, and each one is measured:
 *
 *   sensor --[driver: radio, library of Xsens, xsens_mtw_client, node]--> publish
 *          --[ROS 2]--> callback of the listener
 *
 * The performance test of xsens_mtw_client splits the first one further. The sensors, the rate and
 * publish_together are those of the parameter file. The limits are at the top of this file.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "results.hpp"
#include "running_node.hpp"
#include <human_msgs/msg/inertial_sensor_array.hpp>

namespace xsens_mtw_client_ros2::test
{
namespace
{

using human_msgs::msg::InertialSensor;
using human_msgs::msg::InertialSensorArray;
using std_srvs::srv::Trigger;
using Transition = RunningNode::Transition;

/* The limits. Four sensors near the station stay below them. */
constexpr double kRateError = 0.02;       /**< part that the rate may be wrong */
constexpr double kLatency = 100.0;        /**< p95 from the time in the message on [ms] */
constexpr double kRos = 5.0;              /**< p99 from publish to the listener [ms] */
constexpr double kTriggerAnswer = 3000.0; /**< longest time of ~/send_trigger [ms] */

int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief One sample of one sensor, and when it came to the listener. */
struct Arrival
{
  double measured{0.0};  /**< the time in the message [ms] */
  double published{0.0}; /**< when the node sent it, from the middleware [ms] */
  double arrived{0.0};   /**< when the listener got it [ms] */
};

/**
 * @brief Writes a time as a number.
 * @param time The time.
 * @return The time [ms].
 */
double toMilliseconds(const rclcpp::Time & time)
{
  return static_cast<double>(time.nanoseconds()) / 1e6;
}

/** @brief One long recording, that all tests look at. */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records. */
  static void SetUpTestSuite()
  {
    running_ = std::make_unique<RunningNode>();
    ASSERT_TRUE(running_->node->set_parameter({"sync_output_1.event", "request"}).successful);
    ASSERT_TRUE(
      running_->change({Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}));
    results_ = std::make_unique<Results>(the_folder, "xsens_mtw_client_ros2");
    rate_ = running_->parameter<double>("rate");
    const auto names = running_->parameter<std::vector<std::string>>("sensors");
    is_together_ = running_->parameter<bool>("publish_together");

    bool is_on = false;
    const auto callback = [&is_on](
                            const InertialSensorArray & message, const rclcpp::MessageInfo & info) {
      const double now = toMilliseconds(running_->node->now());
      const auto published =
        static_cast<double>(info.get_rmw_message_info().source_timestamp) / 1e6;
      for (const InertialSensor & sensor : message.sensors) {
        if (is_on && !std::isnan(sensor.linear_acceleration.x)) { /* NaN: it was missing */
          samples_[sensor.name].push_back({toMilliseconds(sensor.header.stamp), published, now});
        }
      }
    };
    std::vector<rclcpp::Subscription<InertialSensorArray>::SharedPtr> subscriptions;
    for (const std::string & name : names) {
      samples_[name].reserve(static_cast<std::size_t>(rate_ * (the_duration + 1)));
      if (!is_together_) {
        subscriptions.push_back(
          running_->subscribe<InertialSensorArray>(name + "/inertial", callback));
      }
    }
    if (is_together_) {
      subscriptions.push_back(running_->subscribe<InertialSensorArray>("inertial", callback));
    }

    running_->listen(std::chrono::seconds(2)); /* the first ones come before all is quiet */
    is_on = true;
    const std::clock_t start = std::clock();
    running_->listen(std::chrono::seconds(the_duration));
    const double load = static_cast<double>(std::clock() - start) / CLOCKS_PER_SEC / the_duration;
    results_->print(
      "XSENS MTW ROS 2 PERFORMANCE TEST\n  Sensors: %zu, %s\n  Rate: %.0f Hz\n  Duration: %d s\n"
      "  Middleware: %s\n  Load: %.1f %% of one processor core, node and listener",
      names.size(), is_together_ ? "all in one message" : "a topic for each", rate_, the_duration,
      rmw_get_implementation_identifier(), 100.0 * load);
  }

  /** @brief Closes the station, and saves the results. */
  static void TearDownTestSuite()
  {
    running_.reset();
    results_.reset();
  }

  /**
   * @brief Finds the times between the arrivals of each sensor.
   * @return The times of all sensors [ms].
   */
  static std::vector<double> intervals()
  {
    std::vector<double> all;
    for (const auto & [name, samples] : samples_) {
      for (std::size_t i = 1; i < samples.size(); ++i) {
        all.push_back(samples[i].arrived - samples[i - 1].arrived);
      }
    }
    return all;
  }

  /**
   * @brief Finds the times from one moment of each message to another one.
   * @param from The first moment.
   * @param to The second.
   * @return The times of all sensors [ms].
   */
  static std::vector<double> layer(double Arrival::*from, double Arrival::*to)
  {
    std::vector<double> all;
    for (const auto & [name, samples] : samples_) {
      for (const Arrival & sample : samples) {
        all.push_back(sample.*to - sample.*from);
      }
    }
    return all;
  }

  /** @brief Gives the time between two messages, as it should be [ms]. */
  static double period() { return 1000.0 / rate_; }

  static inline std::unique_ptr<Results> results_;                    /**< screen and files */
  static inline std::unique_ptr<RunningNode> running_;                /**< the node */
  static inline std::map<std::string, std::vector<Arrival>> samples_; /**< of each sensor */
  static inline double rate_{0.0};                                    /**< [Hz] */
  static inline bool is_together_{false};                             /**< all in one message */
};

TEST_F(PerformanceTest, RateOfTheMessages)
{
  results_->begin("RATE OF THE MESSAGES", "from the arrivals at the listener");
  for (const auto & [name, samples] : samples_) {
    ASSERT_GT(samples.size(), 1U) << name;
    const double length = samples.back().arrived - samples.front().arrived;
    const double rate = 1000.0 * static_cast<double>(samples.size() - 1) / length;
    results_->print("  %s: %.2f of %.0f messages per second", name.c_str(), rate, rate_);
    EXPECT_NEAR(rate, rate_, kRateError * rate_) << name;
  }
}

TEST_F(PerformanceTest, MessageJitter)
{
  results_->begin("MESSAGE JITTER", "time between two messages of a sensor at the listener");
  const Statistics all =
    results_->add("arrival_interval", intervals(), {0.5 * period(), 1.5 * period()});
  EXPECT_NEAR(all.mean, period(), period() / 4);
}

TEST_F(PerformanceTest, LayerOfTheDriver)
{
  results_->begin(
    "LAYER 1, DRIVER",
    "sensor to publish: radio, client and node; the shortest radio way counts as 0");
  results_->add("driver", layer(&Arrival::measured, &Arrival::published));
}

TEST_F(PerformanceTest, LayerOfRos)
{
  results_->begin("LAYER 2, ROS 2", "publish to callback of the listener");
  EXPECT_LT(results_->add("ros2", layer(&Arrival::published, &Arrival::arrived)).p99, kRos);
}

TEST_F(PerformanceTest, AllLayers)
{
  results_->begin(
    "ALL LAYERS", "sensor to callback of the listener; the shortest radio way counts as 0");
  EXPECT_LT(results_->add("total", layer(&Arrival::measured, &Arrival::arrived)).p95, kLatency);
}

TEST_F(PerformanceTest, SpreadOfTheSensors)
{
  if (samples_.size() < 2 || is_together_) {
    GTEST_SKIP() << "It needs two sensors, each with its own topic.";
  }
  results_->begin("SPREAD OF THE SENSORS", "first to last message of one moment at the listener");
  std::vector<double> spread;
  for (const Arrival & sample : samples_.begin()->second) {
    double first = sample.arrived;
    double last = first;
    bool is_complete = true;
    for (const auto & [name, samples] : samples_) {
      const auto other = std::lower_bound(
        samples.begin(), samples.end(), sample.measured - period() / 2,
        [](const Arrival & one, double time) { return one.measured < time; });
      if (other == samples.end() || other->measured > sample.measured + period() / 2) {
        is_complete = false; /* it did not come */
        break;
      }
      first = std::min(first, other->arrived);
      last = std::max(last, other->arrived);
    }
    if (is_complete) {
      spread.push_back(last - first);
    }
  }
  EXPECT_LT(results_->add("spread", spread).p95, period());
}

TEST_F(PerformanceTest, TimeOfATrigger)
{
  results_->begin("TRIGGER", "from the call of ~/send_trigger to its answer");
  std::vector<double> answered;
  for (int i = 0; i < 5; ++i) {
    const double start = toMilliseconds(running_->node->now());
    const auto answer = running_->call<Trigger>("send_trigger");
    answered.push_back(toMilliseconds(running_->node->now()) - start);
    ASSERT_TRUE(answer) << "no answer";
    ASSERT_TRUE(answer->success) << answer->message;
    running_->listen(std::chrono::seconds(1));
  }
  EXPECT_LT(results_->add("trigger", answered).max, kTriggerAnswer);
}

}  // namespace
}  // namespace xsens_mtw_client_ros2::test

/**
 * @brief Measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
 */
int main(int argc, char ** argv)
{
  using namespace xsens_mtw_client_ros2;
  testing::InitGoogleTest(&argc, argv);
  const std::vector<std::string> words = rclcpp::init_and_remove_ros_arguments(argc, argv);
  for (std::size_t i = 1; i < words.size(); i += 2) {
    const bool has_value = i + 1 < words.size();
    if (has_value && words[i] == "--seconds") {
      test::the_duration = std::max(1, std::atoi(words[i + 1].c_str()));
    } else if (has_value && words[i] == "--save") {
      test::the_folder = words[i + 1];
    } else {
      std::fprintf(stderr, "%s: only --seconds and --save, with a value.\n", words[i].c_str());
      return 1;
    }
  }
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
