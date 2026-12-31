# xsens_mtw_client_ros2

[![Build](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/xsens_mtw_client_ros2/actions/workflows/lint.yml)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

ROS 2 node for the **Xsens MTw** motion trackers. It uses the library [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client) and the messages of [human_msgs](https://github.com/horus-arch/human_msgs).

<p align="center">
  <img src="docs/images/awinda.jpg" width="700" alt="The Awinda station with its MTw sensors">
</p>

## Features

- Acceleration, angular velocity, magnetic field, air pressure and orientation
- One topic for each sensor, or one with all sensors together
- Orientation, with the filter VQF, a complementary filter, or the one of Xsens
- Messages as soon as the data arrives
- Gyroscope calibration
- Sync support, with a trigger service
- Critical and optional sensors
- Rate, calibration, battery and radio on `/diagnostics`
- Lifecycle node

The node does not offer everything that the library [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client) can do, for example the finer settings of the sync connectors. That is out of the scope of this package, but [contributions](#contributing) are welcome.

## Architecture

The node is a lifecycle node, and only wraps the library: that does the connection and all calculations. The library calls the node on its own thread, and the data is published there.

```mermaid
flowchart LR
    station(["Awinda station<br/>and its MTw"])
    config["config/xsens_mtw.yaml"]
    services(["~/calibrate_imu<br/>~/send_trigger"])

    subgraph node["xsens_mtw, a lifecycle node"]
        lifecycle["<b>XsensMtwNode</b><br/>steps of the lifecycle<br/>and the services"]
        client["<b>xsens_mtw_client</b><br/>connection · filter<br/>calibration · report"]
        publisher["<b>DataPublisher</b><br/>values to human_msgs"]
        diagnostics["<b>diagnostics</b><br/>report to words"]
        lifecycle --> client
        client -->|"sample, frame<br/>or trigger"| publisher
        client -->|"report"| diagnostics
    end

    config -->|"parameters"| lifecycle
    services --> lifecycle
    station <--> client
    publisher --> data(["~/name/inertial<br/>or ~/inertial<br/>~/trigger"])
    diagnostics --> state(["/diagnostics"])
```

## The folder

| Folder | What goes in |
|---|---|
| `include/xsens_mtw_client_ros2/`, `src/` | the node |
| `parameters/` | [the declaration of all parameters](parameters/xsens_mtw_parameters.yaml) |
| `config/` | the parameter file to copy and change |
| `launch/` | the launch file, which is also the example |
| `test/` | the tests, without and with hardware |
| `docs/` | the pictures |

## Requirements

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client#requirements), with the MT SDK of Xsens
- [human_msgs](https://github.com/horus-arch/human_msgs)

## Build

In the `src` folder of a workspace:

```bash
vcs import . < xsens_mtw_client_ros2/xsens_mtw_client_ros2.repos
```

In the workspace. When the SDK of Xsens is not in `/usr/local/xsens`, set `XSENS_SDK_DIR` to its folder first:

```bash
rosdep install --from-paths src --ignore-src -y
```

```bash
colcon build --packages-up-to xsens_mtw_client_ros2
```

After this first build, there are short commands in the folder of this package, with the workspace sourced: `make build`, `make test`, and `make` alone shows all of them.

## Usage

1. Find the numbers of your sensors: they are printed on them. This program of the library lists them too; move the sensors first, that wakes them up.

```bash
xsens_mtw_monitor
```

2. Copy [the parameter file](config/xsens_mtw.yaml), and write your sensors into the copy. In `sensors` leave only the ones that you have; one is enough:

```yaml
/**:
  ros__parameters:
    sensors: [pelvis, shank]
    pelvis: {id: "00B4A1C2", segment: pelvis}
    shank: {id: "00B4A1C3", segment: right_lower_leg}
```

3. Start the node:

```bash
ros2 launch xsens_mtw_client_ros2 xsens_mtw.launch.py config:=$HOME/my_sensors.yaml
```

4. Look at the data:

```bash
ros2 topic echo /sensors/xsens_mtw/pelvis/inertial
```

The launch file does the first two steps of the lifecycle by itself:

| Step | What the node does |
|---|---|
| `configure` | reads the parameters, opens the station, waits for the sensors and starts to measure |
| `activate` | turns the data on |
| `deactivate` | turns the data off; the sensors go on measuring, so their orientation stays right |
| `cleanup` | stops the sensors and closes the station |

When a step fails, the log says what to do. Then try it again, here for `configure`:

```bash
ros2 lifecycle set /sensors/xsens_mtw configure
```

The log also says when a warning begins and when it is over, for example that too little data arrives. `/diagnostics` shows how it is now.

### When something is lost

A sensor that was out of reach sends its data again by itself. But after some time without data its calibration is lost, because nobody knows how it has turned. After `lost_timeout` it is lost.

What happens then depends on `critical`:

| A sensor that is lost, or its calibration | What the node does |
|---|---|
| critical | goes through `on_error` to `unconfigured`, and stays there. `configure` and `activate` connect again |
| not critical | warns in the log and on `/diagnostics`; the rest goes on. When nothing is left, it goes to `unconfigured` too |

`critical` is `[all]`, `[none]`, or the names of some sensors.

When the station is gone, for example because its USB cable is out, all sensors are lost, and the node goes to `unconfigured`. Plug the cable in, then `configure` and `activate`. For a sensor that was switched off or charged, do `deactivate`, `cleanup`, `configure` and `activate`.

### Parameters

The most important ones. All of them are in [the parameter file](config/xsens_mtw.yaml), with their explanation: check it before the first start. The node reads them in the step `configure`.

| Parameter | Description |
|---|---|
| `sensors` | names of the sensors that are used; each one has its own block |
| `<name>.id` | the number printed on the sensor, with quotes |
| `<name>.segment` | the part of the body that it is on. The names are in [Segment](https://github.com/horus-arch/human_msgs/blob/main/msg/Segment.msg) |
| `rate` | samples per second. The highest one depends on the number of sensors: see [Rates](#rates) |
| `publish_together` | `false`: a topic for each sensor. `true`: one topic with all sensors of one moment |
| `critical` | what must work: `[all]`, `[none]`, or the names of some sensors |
| `lost_timeout` | after so many seconds without data a sensor is lost |
| `time_source` | the time of the messages: `estimate`, when it was measured, or `arrival`, when it arrived |
| `diagnostics_period` | seconds between two messages on `/diagnostics`. A loss is looked for at the same time |
| `filter` | who calculates the orientation: `vqf`, `complementary`, the filter of Xsens as `xsens_human` or `xsens_vru`, or `none` |
| `magnetometer` | only for `vqf`: use the magnetometer for the heading; steel nearby disturbs it |
| `magnetic_unit` | what 1 of the magnetometer is, in T. With 0 the magnetic field is `NaN` |
| `sync_input`, `sync_output_1`, `sync_output_2` | the sync connectors of the station |

### Rates

More sensors, lower rate:

| Sensors | Highest rate |
|---|---|
| 1 to 5 | 120 Hz |
| 6 to 9 | 100 Hz |
| 10 | 80 Hz |
| 11 to 20 | 60 Hz |
| 21 to 32 | 40 Hz |

### Topics

| Topic | Description |
|---|---|
| `~/<name>/inertial` | one sensor, as soon as its data comes. With `publish_together: false` |
| `~/inertial` | all sensors of one moment in one message; the values of a missing one are `NaN`. With `publish_together: true` |
| `~/<name>/pressure` | the pressure of the air at a sensor. The sensors send it less often than the rest: 50 times per second at 100 Hz. Only with `publish_pressure` |
| `~/trigger` | when something happened on a sync input, or when `~/send_trigger` gave its pulse; `source` says which. Only when one of them is used |
| `/diagnostics` | how the station and each sensor work, each `diagnostics_period` while the data is on |

The time in a message is that of the measurement, the same for all sensors at one moment. With `time_source: arrival` it is when the data arrived.

The axes, the units and where to wear the sensors: see [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client#axes-and-units). The node publishes no transforms.

### Services

| Service | When | Description |
|---|---|---|
| `~/calibrate_imu` | after `configure` | measures the offset of each gyroscope for 3 s, with **all sensors still**. The orientation begins again with heading 0, but not that of the filters of Xsens |
| `~/send_trigger` | after `activate` | one pulse on each sync output that has `event: request` |

Both answer at the end, and each call of `~/calibrate_imu` measures again. With each new calibration the topic with the orientation gets a new publisher, so that a listener can notice it.

```bash
ros2 service call /sensors/xsens_mtw/calibrate_imu std_srvs/srv/Trigger
```

To line up a system that records by itself, connect it to a sync output with `event: request`, and call `~/send_trigger` when both record. The time of the pulse is on `~/trigger`.

```bash
ros2 service call /sensors/xsens_mtw/send_trigger std_srvs/srv/Trigger
```

> [!IMPORTANT]
> - **Nothing calibrates by itself,** unless you set `calibrate_imu_at_connect`. Until then the log and `/diagnostics` say "not calibrated". It is lost at `cleanup`.
> - **Each sensor has its own heading** with the filters `vqf` and `complementary`, unless `vqf` uses the `magnetometer`. To use several together, correct it with a pose of the person at the start.
> - **The filters of Xsens start with the magnetic heading.** Steel or a magnet nearby makes it wrong.

What to do with an error of the station or of a sensor: see [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client#when-something-goes-wrong).

## Tests

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | parameters, messages and diagnostics |
| Feature | the station and sensors | lifecycle, topics and services |
| Performance | the station and sensors | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, lay the sensors flat and still on a table. They start the node themselves, with your parameters.

```bash
ros2 run xsens_mtw_client_ros2 feature_test --ros-args --params-file $HOME/my_sensors.yaml
```

```bash
ros2 run xsens_mtw_client_ros2 performance_test --seconds 60 --ros-args --params-file $HOME/my_sensors.yaml
```

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the distance to the station, other radio traffic or a busy computer can cause it too.

## Documentation

- **The device and its values:** [xsens_mtw_client](https://github.com/horus-arch/xsens_mtw_client), and the [MTw Awinda User Manual](https://www.xsens.com/hubfs/Downloads/Manuals/MTw_Awinda_User_Manual.pdf)
- **The messages:** [human_msgs](https://github.com/horus-arch/human_msgs)

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with a station and sensors.
- A new feature needs a test.

## Acknowledgements

- Kevin Sommler, for [xsens_mtw_driver_ros2](https://github.com/ksomml/xsens_mtw_driver_ros2), a ROS 2 driver for the same sensors.

## License

MIT, see [LICENSE](LICENSE).
