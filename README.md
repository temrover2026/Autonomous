# TEMRover

Autonomous navigation for the TEMRover: an AgileX Scout 2.0 rover that tows the EM Loupe Tx and Rx
carts along survey lines. ROS 2 Humble, Python, Gazebo Fortress for simulation.

The rover drives each survey line, turns, and drives the next one. It uses RTK GNSS for position,
wheel odometry and an IMU for motion, and a LiDAR to stop for and drive around obstacles. A web
dashboard shows the map and has the Start, Pause and Emergency stop buttons.

## Terms

| Term | Meaning |
|---|---|
| rover | The Scout 2.0 |
| Tx and Rx carts | The two EM Loupe carts towed behind the rover |
| survey line | One straight line of the survey grid |
| spot turn | The rover turns in place (rover only) |
| U-turn | The rover drives a curve to the next survey line (needed with the carts) |
| site file | A YAML file with the position, direction and size of one survey grid |
| navigator | The node that decides where to drive (`survey_navigator`) |
| dashboard | The web page for the operator |

## How it works

```
RTK GNSS ──┐
odometry ──┤                         ┌─> /cmd_vel ─> Gazebo, or CAN bridge ─> rover
IMU ───────┼─> navigator (20 Hz) ────┤
LiDAR ─────┘                         └─> status, paths, obstacles ─> dashboard
dashboard buttons ─> navigator
```

1. The site file gives the survey grid. The navigator builds a mission: survey lines joined by
   spot turns or U-turns.
2. The pose estimator combines GNSS, odometry and IMU into position and heading. The IMU's own Kalman heading
   (gyro + magnetometer, from `imu_processing`) corrects the heading once its offset to the map is learned
   from GNSS course and checked on a turn.
3. The navigator follows the mission with pure pursuit: it steers towards a point 1.5 m ahead on the path.
4. LiDAR returns on the path make the rover detour, or stop if there is no room.
5. After each turn the rover stops at the start of the next survey line and waits for Start.

The same navigator runs in simulation and on the rover.

## Install

Ubuntu 22.04 with ROS 2 Humble.

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-rosbridge-server ros-humble-web-video-server ros-humble-usb-cam \
  ros-humble-nmea-navsat-driver
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Zephyr0609/TemRover.git
cd ~/ros2_ws && colcon build --symlink-install
```

On the rover (LattePanda) the repository is in `~/workspace/TemRover` and is built in `~/workspace`,
on top of the team's `~/ros2_ws`. That workspace provides the LiDAR driver (`sllidar_ros2`) and
`rtk_gps_bridge.py`; neither is in this repository.

```bash
cd ~/workspace && source ~/ros2_ws/install/setup.bash && colcon build --symlink-install
pip install icm20948 smbus2      # only for the IMU
sudo usermod -aG i2c $USER       # read /dev/i2c-1 (the IMU) without sudo; log out and in again
```

The IMU needs its calibration files in `~/imu_calibration/` before the first field run: see
[`imu_processing/README.md`](imu_processing/README.md) (gyro bias with `cal_gyro_record`, magnetometer with
`cal_mag_record` and `calibrate_mag`). `run.sh field` stops if they are missing.

## Run the simulation

```bash
cd ~/ros2_ws/src/TemRover/scout_navigation
./run.sh sim
```

Gazebo opens with the rover and the test obstacles. Open the dashboard at <http://localhost:8000>.
The rover starts by itself. At the start of each new survey line it waits: press **Start line N**.

| Argument | Default | Meaning |
|---|---|---|
| `site:=royal_park.yaml` | `survey.yaml` | Site file from `config/` |
| `carts:=true` | `false` | Tow the Tx and Rx carts (U-turns instead of spot turns) |
| `obstacles:=false` | `true` | Leave out the test obstacles |
| `world:=royal_park.sdf.xacro` | `flat_field.sdf.xacro` | Gazebo world from `worlds/` |
| `gz_args:='-r -s -v 1'` | `-r -v 2` | `-s` runs Gazebo without a window |

Example, Royal Park with the carts:

```bash
./run.sh sim world:=royal_park.sdf.xacro site:=royal_park.yaml obstacles:=false carts:=true
```

## Run on the rover

1. Put the rover at the start of line 1, facing along the line. With the carts, start `headland`
   metres (see `config/payload.yaml`) before the line so the carts are straight when the line begins.
2. Keep the RC remote in hand. It always overrides the navigator.
3. Start everything with one command:

```bash
cd ~/workspace/TemRover/scout_navigation
ROS_WS=~/workspace ./run.sh field site:=concrete_lawn.yaml
```

4. Open the dashboard at `http://<rover-ip>:8000` and wait for the GNSS light.
5. Press **Start survey**. Press **Start line N** at each new survey line.

| Argument | Default | Meaning |
|---|---|---|
| `site:=name.yaml` | `survey.yaml` | Site file from `config/` |
| `payload:=survey.yaml` | `payload.yaml` | Rover only, no carts |
| `imu:=false` | `true` | No IMU. Also set `dead_reckoning: true` in the site file |
| `imu_source:=driver` | `controls` | Gyro-only `imu_driver` instead of `imu_processing` (no Kalman heading) |
| `i2c_bus:=N` | `1` | I2C bus of the IMU |
| `imu_plot:=true` | `false` | Also open the `imu_processing` heading plot window (needs a display on the rover) |
| `calibration_dir:=<dir>` | `~/imu_calibration` | IMU calibration files |
| `record:=false` | `true` | Do not record a bag |
| `bag_dir:=<dir>` | `~/temrover_bags/field_<date>_<time>` | Where the bag goes |
| `lidar:=false` | `true` | No LiDAR, so no obstacle avoidance |
| `camera:=false` | `true` | No camera |
| `gnss:=false` | `true` | Do not start the RTK bridge |
| `lidar_port:=/dev/ttyUSB0` | `/dev/ttyUSB0` | LiDAR serial port |
| `rtk_source:=gs18` | `vicpos` | RTK correction source |
| `ntrip_mount:=RTXNet-RTCM32` | `RTXNet-RTCM32` | VicPos NTRIP mountpoint |

`run.sh field` brings up `can0`, then starts the navigator, CAN bridge, IMU driver, RTK GNSS, LiDAR
and dashboard. Do not also start RTK GPS from the team's dashboard (port 5000): only one program
can use the GNSS serial port.

#### Use a GS18 base station

Connect the LattePanda to the GS18 Wi-Fi. Get the caster IP address, TCP port and mountpoint from the base operator.
If the caster requires authentication, confirm that the rover's `rtk_gps_bridge.py` can use the GS18 credentials.

```bash
ROS_WS=~/workspace ./run.sh field site:=concrete_lawn.yaml rtk_source:=gs18 \
  gs18_host:=BASE_IP gs18_port:=BASE_PORT gs18_mount:=MOUNTPOINT
```

Check that the LG290P reports RTK Fixed. Omit `rtk_source:=gs18` to use VicPos with its local proxy.

### Dashboard

| Control | Effect |
|---|---|
| Start survey / Start line N | The rover drives |
| Pause | The rover stops and keeps its progress |
| Emergency stop | The rover stops. Resume resets the survey to line 1 |

The map shows the survey lines, the planned turns (dashed), the tracks of the rover and the carts,
and the obstacles the LiDAR sees. Cart positions come from a model of the linkages, not from sensors.
The Heading plot shows the last minute of the EKF heading, the IMU Kalman heading and the magnetometer
heading, all in degrees anticlockwise from east. Its title shows the IMU stage: learning (offset from GNSS
course, needs a straight run), check on next turn, or in EKF.

### IMU heading and recording

The IMU is the `imu_processing` package (merged from the Controls repository, commit `64314b9`, unchanged):
`imu_raw_live` reads the ICM-20948 at 100 Hz (on the rover it is on I2C bus 1 at `0x68`; the launch passes
`i2c_bus:=1`, since the node's own default is bus 2), `imu_cal_live` applies the gyro bias and
magnetometer calibration, `heading_live` fuses gyro and magnetometer into `/imu/heading_kalman`. The navigator
takes its yaw rate from `/imu/gyr_cal` and uses `/imu/heading_kalman` as follows (parameters in `survey.yaml`):

1. **Learning.** While the rover drives straight, map heading minus IMU heading is averaged over 20 GNSS
   course samples. That offset holds the magnetic declination and the IMU mounting, so neither is measured.
2. **Checking.** On the next turn the IMU heading must turn with the EKF to within 15°. A magnetometer whose
   sign or axes disagree with the gyro fails here and is never used; the log says so.
3. **In EKF.** Every control step the IMU heading corrects the EKF heading. Headings more than 3 standard
   deviations off (a disturbed magnetometer) are rejected; 40 in a row and the offset is relearned.

`imu_heading_mode: fixed` with `imu_heading_offset` skips learning; `disabled` leaves the EKF as before.

`run.sh field` records a bag (`ros2 bag record`) of every IMU stage, the headings, GNSS, odometry, `/cmd_vel`,
`/estimated_pose` and `/survey_status`. `survey_status` carries the EKF heading and its standard deviation,
the IMU and magnetometer headings in the map frame, the IMU stage and offset, and the last innovation, so
the EKF noise settings and the steering gains can be tuned offline: `ros2 bag play ~/temrover_bags/<run>`.

### New site

Copy `config/field_today.yaml` and set:

| Parameter | Meaning |
|---|---|
| `origin_latitude`, `origin_longitude` | Start of line 1 |
| `grid_bearing` | Direction of line 1, radians anticlockwise from east |
| `grid_length` | Length of each survey line (m) |
| `grid_width`, `line_spacing` | Lines = width / spacing + 1. Negative spacing puts line 2 on the right |
| `anchor_to_origin: true` | Lay the grid on the coordinates, not on where the rover starts |

Rebuild (`colcon build --symlink-install`) so the new file is installed, then pass `site:=<file>`.

## Files

Everything is in `scout_navigation/` unless noted.

### Nodes and libraries: `scout_navigation/`

| File | What it does |
|---|---|
| `survey_navigator.py` | The navigator node. Follows the mission, handles obstacles, Pause and Emergency stop, publishes `/cmd_vel` and the dashboard status |
| `pose_estimator.py` | Kalman filter for position and heading from GNSS, odometry and IMU |
| `survey_grid.py` | Builds the mission: survey lines, spot turns, U-turns |
| `obstacle_monitor.py` | Turns a LiDAR scan into obstacle points: removes ground, keeps a 60° cone ahead |
| `detour.py` | Path around an obstacle and back to the survey line |
| `geodesy.py` | Latitude/longitude to local east/north metres |
| `scout_can_bridge.py` | Rover only. `/cmd_vel` to Scout 2.0 CAN frames, chassis feedback to `/odom`. Stops the rover if commands stop arriving |
| `imu_heading.py` | When the IMU Kalman heading may correct the EKF: learns its offset, checks it on a turn |
| `imu_driver.py` | Rover only, with `imu_source:=driver`. Gyro-only ICM-20948 reader publishing `imu/data` |
| `ntrip_proxy.py` | Rover only. Sits between the RTK bridge and the correction service so the corrections arrive intact |
| `survey_marker.py` | Simulation only. Draws the survey lines and their ends in Gazebo |

### Launch files: `launch/` and `run.sh`

| File | What it starts |
|---|---|
| `run.sh` | One command per run: `./run.sh sim` or `./run.sh field` |
| `sim.launch.py` | `gazebo.launch.py` + `dashboard.launch.py` |
| `gazebo.launch.py` | Gazebo world, rover model, obstacles, ROS bridge, navigator |
| `field.launch.py` | `hardware.launch.py` + `dashboard.launch.py` + RTK GNSS + LiDAR + bag recording |
| `hardware.launch.py` | Navigator, CAN bridge, IMU (`imu_processing` nodes) |
| `dashboard.launch.py` | rosbridge (9090), video server (8080), web page (8000) |

### Parameters: `config/`

| File | Contents |
|---|---|
| `survey.yaml` | All defaults: speed, obstacle distances, LiDAR geometry, filter noise. Every parameter is commented |
| `payload.yaml` | Tx and Rx carts: linkage geometry, U-turn radius, run past each line end |
| `rover.yaml` | Real rover only: sensor mounting (the LiDAR faces backwards) |
| `royal_park.yaml`, `south_lawn.yaml`, `concrete_lawn.yaml` | Site files |
| `field_today.yaml` | Site file template for a short field test |
| `field_2026_09_21.yaml` | Site file of the 21 Sep field test, with the settings used without RTK |
| `obstacles.yaml` | The test obstacles of the simulation |
| `survey.rviz` | RViz view of the same data as the dashboard |

Parameters are layered: `survey.yaml`, then `rover.yaml` (rover only), then `payload.yaml`, then the site file.

### Other folders

| Path | Contents |
|---|---|
| `web/index.html` | The dashboard page (`roslib.min.js` is its ROS library) |
| `description/` | Models added to the Scout: sensors (`temrover_sensors.xacro`), Tx and Rx carts (`temrover_carts.xacro`), and `temrover_extras.xacro` which includes both |
| `worlds/` | Gazebo worlds (`flat_field`, `rough_field`, `royal_park`) and the test obstacles |
| `resource/` | Surveyed grid points of South Lawn |
| `results/` | Figures and videos from tests |
| `test/` | Standard ROS style checks |
| `research_log.md` | What was tried, what was found, and why each design choice was made |
| `architecture.zh.md`, `research_log.zh.md` | Chinese versions |
| `../scout_description/` | AgileX's Scout 2.0 model, adapted for Gazebo Fortress |
| `../imu_processing/` | ICM-20948 reading, calibration and Kalman heading (from the Controls repository); its own README |

### Tools: `experiments/`

Run from `scout_navigation/` with `PYTHONPATH=.:experiments python3 experiments/<file>`.

| File | Purpose |
|---|---|
| `turn_design.py` | Linkage angles of the carts through a U-turn, for choosing the turn radius |
| `detour_run.py` | Records a simulated run through the test obstacles and scores it |
| `compare_planners.py` | Overlays two recorded runs |
| `bench_scan.py` | Fake LiDAR for testing detours with the rover on blocks |
| `can_loopback_test.py` | Tests the CAN bridge on a virtual CAN interface |
| `rover_nudge.py`, `spin_test.py` | Rover calibration: straight drive and spot turn |
| `make_royal_park_world.py` | Builds the Royal Park world from the drone survey |
| `make_terrain.py` | Builds the uneven ground of `rough_field` |
| `make_avoidance_figures.py` | Draws the obstacle avoidance diagrams in `results/figures/` |
| `record_video.py`, `compose_video.py` | Record the simulation camera; join two videos side by side |
| `survey_config.py` | Reads the parameter files for the tools above |

## Known limits

- In the field the rover weaves 0.3–0.5 m around the survey line. Heading is the cause: wheel odometry
  slips on grass. The IMU heading is meant to fix this; it has been tested in simulation with synthetic
  sensors only, not on the rover yet.
- The magnetometer heading is not tilt-compensated, and the rover's motors and steel disturb it: calibrate
  the magnetometer with the IMU mounted on the rover.
- U-turns with the Tx and Rx carts work in simulation only; they are not tested in the field.
- The rover must start facing along line 1. It cannot drive itself to the start.
