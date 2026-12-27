# ROS2 HackRF Antenna Calibration Node

ROS 2 node that measures the horizontal radiation pattern of an antenna mounted on a robot. The robot turns on the spot in fixed steps. At each step a HackRF measures the signal strength of a stationary beacon, and the node stores the result together with the antenna orientation in a JSON lookup table.

The robot really moves. Keep the area around it clear and an emergency stop within reach.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- HackRF One connected over USB
- A base that accepts `geometry_msgs/msg/Twist` on the velocity topic and can turn on the spot. `TwistStamped` is not supported.
- TF from `odom` to `base_link` (odometry) and from `base_link` to the antenna frame
- A beacon that sends short bursts of 100 to 500 microseconds, at least 30 of them in 3 seconds. The default frequency of 2480 MHz is BLE advertising channel 39.

Install the dependencies:

```bash
sudo apt install python3-colcon-common-extensions python3-pip python3-numpy python3-scipy hackrf libhackrf0
sudo apt install ros-jazzy-launch-ros ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-common
pip install --user --break-system-packages pyhackrf2
```

Check that the HackRF is found:

```bash
hackrf_info
```

If access is denied, add your user to the `plugdev` group and log in again:

```bash
sudo usermod -aG plugdev $USER
```

## Build

The repository is a colcon workspace. Run this in its root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

If the workspace still contains `build`, `install` and `log` folders from an older checkout, delete them first. They contain absolute paths from the machine they were built on.

## Setup

1. Place the beacon at the same height as the antenna, with a clear line of sight and as few reflecting surfaces nearby as possible.
2. Place the robot so that the x axis of `base_link` points straight at the beacon.
3. Measure the horizontal distance from the origin of `base_link` to the beacon and set it as `beacon_distance`.
4. Make sure nothing else publishes on the velocity topic.

The node works out the beacon position from the starting pose. An error in the starting direction shifts every recorded angle by about the same amount.

## Run

With the launch file:

```bash
ros2 launch hackrf_antenna_cali calibration.py
```

The launch file sets all parameters. Edit `src/hackrf-antenna-cali/launch/calibration.py` and build again to change them.

To set parameters on the command line, start the node directly:

```bash
ros2 run hackrf_antenna_cali main.py --ros-args -p beacon_distance:=3.0 -p step:=15.0 -p out_file:=antenna_1.json
```

Write numbers with a decimal point. ROS 2 rejects `step:=15` because the parameter is a double.

With the default step of 10 degrees a run has 36 measurements and takes a few minutes. The robot then turns back to its starting direction and takes one more measurement, which is only logged.

Ctrl+C stops the robot and ends the run. A dropped SSH connection does the same, even with `nohup`. A run started in the background with `&` can continue after a normal `exit`.

To stop a run from another terminal, send the signal to the node:

```bash
pkill -f hackrf_antenna_cali/main.py
```

Do not kill the `ros2 run` or `ros2 launch` process. They do not pass the signal on, and the robot keeps moving.

## Parameters

| Name | Default | Description |
| --- | --- | --- |
| `out_file` | `lookup.json` | Output file. A relative path is resolved from the directory the node is started in. |
| `frequency` | `2480.0e6` | Beacon frequency in Hz |
| `target_link` | `odom` | Fixed frame |
| `base_link` | `base_link` | Robot frame, used for the beacon position and for turning |
| `antenna_link` | `antenna_link_1` | Antenna frame |
| `beacon_distance` | `2.0` | Distance from `base_link` to the beacon in metres |
| `cmd` | `/cmd_vel` | Velocity topic |
| `rssi_threshold` | `-26.5` | Lowest RSSI in dBFS that counts as valid |
| `step` | `10.0` | Step size in degrees. Must divide 360 evenly. |

`rssi_threshold` also applies to the weak directions of the antenna. If real minima of the pattern are marked as invalid, lower it.

These values are constants at the top of `main.py`:

| Name | Value | Description |
| --- | --- | --- |
| `SAMPLE_RATE` | `8e6` | HackRF sample rate in Hz |
| `MEASURE_SECONDS` | `3.0` | Recording time per step |
| `LNA_GAIN` | `40` | HackRF LNA gain in dB |
| `VGA_GAIN` | `24` | HackRF VGA gain in dB |
| `MIN_SPEED_W` | `0.15` | Slowest turning speed in rad/s, used just before the target |
| `YAW_TOLERANCE` | 1 degree | Remaining angle at which the turn stops |

## Output

The output file is a JSON list with one entry per step. It is rewritten after every step, so an aborted run keeps the steps measured so far. A new run overwrites an existing file with the same name.

| Field | Description |
| --- | --- |
| `orientation_w`, `orientation_x`, `orientation_y`, `orientation_z` | Antenna orientation in the fixed frame as a quaternion |
| `avg_rssi` | Median burst power in dBFS, `null` if no burst was found |
| `corrected_rssi` | `avg_rssi` with the distance correction applied, `null` if no burst was found |
| `rel_angle_deg` | Direction of the beacon seen from the antenna, -180 to 180 degrees |
| `distance_m` | Horizontal distance from the antenna to the beacon in metres |
| `fspl_corr_db` | Distance correction in dB |
| `vld` | `true` if at least 30 bursts were found and `avg_rssi` is above `rssi_threshold` |
| `step` | Commanded angle in degrees, counted from the start |
| `gain_lna`, `gain_vga` | Gains used for the measurement in dB |

Use `rel_angle_deg` and `corrected_rssi` for the antenna pattern and skip entries where `vld` is `false`. `step` is only the commanded angle and has the opposite sign.

RSSI values are in dBFS and depend on the gains. They describe the relative shape of the pattern, not the absolute antenna gain in dBi.

## How it works

### Orientation

Angles follow the ROS convention: x points forward, y points left and counter-clockwise is positive. The robot turns counter-clockwise.

The heading for step `i` is `start_yaw + i * step`. The node turns until the odometry reports that heading and slows down on the way. Because every heading is counted from the start, an overshoot in one step is not carried over to the next. The orientation is read from TF after each measurement, so the file contains the angle that was reached and not the one that was commanded.

The direction of the beacon in the antenna frame is:

```text
rel_angle = atan2(beacon_y - antenna_y, beacon_x - antenna_x) - antenna_yaw
```

An angle of 0 degrees means that the x axis of the antenna frame points at the beacon. At 90 degrees the beacon is to the left of the antenna.

### Distance correction

An antenna that is not mounted in the centre of rotation moves closer to the beacon and further away during a turn. The free-space path loss is used to convert each value to `beacon_distance`:

```text
corrected_rssi = avg_rssi + 20 * log10(distance_m / beacon_distance)
```

### RSSI

The HackRF is tuned 2 MHz below the beacon to keep its DC offset out of the signal. The samples are shifted back in software, low-pass filtered at 0.75 MHz and split into windows of 100 microseconds. The median window power is the noise floor. Runs of 1 to 6 windows that are more than 10 dB above it count as bursts. The strongest window of each burst is its power, and `avg_rssi` is the median over all bursts.

## Limitations

- Angles and distances are only as good as the odometry. Wheel slip that the odometry does not see is not corrected.
- Only the horizontal plane is measured. The x axis of the antenna frame must not point straight up or down, and height differences are ignored.
- Reflections from walls, the floor and the robot are part of the result.

## Troubleshooting

| Message or symptom | Cause |
| --- | --- |
| `No TF between odom and base_link` | Odometry is not running or the frame names are different |
| `No TF between odom and antenna_link_1` | The antenna frame is missing in the robot description or `antenna_link` is wrong |
| `Rotation timed out, check cmd_vel and odometry` | The robot does not turn or the odometry has stopped. If the robot stops just before the target, it cannot turn as slowly as `MIN_SPEED_W`. Raise the value, for example to 0.3. |
| `step must divide 360 degrees evenly` | Use a step such as 5.0, 10.0, 15.0 or 30.0 |
| `No HackRF devices attached to host` | Check the USB connection and `hackrf_info` |
| `HackRF returned no IQ samples` | The HackRF was opened but sent no data. Reconnect it. |
| `HACKRF_ERROR_LIBUSB` | Another program is using the HackRF, access is denied or the USB connection was lost. Close the other program and check `hackrf_info`. |
| `RSSI: None` | No bursts were found. Check the beacon and `frequency`. |
| `Valid: False` with an RSSI value | Fewer than 30 bursts were found or the value is below `rssi_threshold` |

## Tests

The package uses the standard ROS 2 linters:

```bash
colcon test
colcon test-result --verbose
```

## License

MIT, as declared in `package.xml`.
