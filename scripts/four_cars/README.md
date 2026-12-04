# Four-Vehicle Racing on Sakhir

This extension runs four independently controlled cars with the installed
F1TENTH Gym physics engine. It provides its own ROS bridge for four vehicles;
do not launch the original two-vehicle bridge at the same time.

Blue starts behind orange, green and purple, with 5 m centre-to-centre spacing
between consecutive vehicles. Blue passes all three on the initial straight.
The cars then use reactive navigation and vehicle following for ten laps each.
Repeated overtaking during the race is outside this experiment's scope.

## Demonstrated configurations

| Scenario | Argument | Normal-phase speed limit | Recording |
| --- | --- | --- | --- |
| Original map, no static obstacles | `clean` | 3.0 m/s | `clean_20261203_151733` |
| Final map, five static obstacles | `obstacles` | 6.0 m/s | `obstacles_20261203_171957` |

Both runs were reported complete with ten laps per vehicle. Videos, recorded
data and CSV tables are in the [Part 2 README](../../part2/README.md#15-recorded-data).
The 7 m/s obstacle experiment had a collision and is not a validated setting.
Speed limits are not constant speeds: the controllers slow for curves,
obstacles and vehicle separation. Initial overtaking uses blue at up to
3.5 m/s and opponents at up to 1.0 m/s, regardless of the normal-phase limit.

## 1. Install the environment

Use Ubuntu 22.04 and ROS 2 Humble. Windows users need an Ubuntu VM or another
working Ubuntu environment. ROS 2 Jazzy is not the tested distribution.

Install ROS 2 Humble using the [official Ubuntu instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
Install and build the simulator following the
[F1TENTH environment tutorial](https://github.com/widegonz/F1Tenth-Repository).
Use `~/F1Tenth-Repository` for the simulator workspace. Its `install/setup.bash`
must exist, and its Python environment must provide the installed `f110_gym`
Gym environment. Installing an arbitrary current Gym package alone is not
equivalent to installing F1TENTH Gym and its compatible dependencies.

Clone this project into your home directory if you have not already done so:

```bash
cd ~
git clone https://github.com/Byron-00/PROYECTO-VNT.git
```

If you already cloned it, update that existing checkout instead of cloning
over it. Preserve any local modifications before updating.

Install the additional ROS and Python dependencies:

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep \
  python3-numpy python3-yaml python3-pil \
  ros-humble-ackermann-msgs ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-tf2-ros \
  ros-humble-rviz2 ros-humble-rosbag2-storage-default-plugins \
  ros-humble-std-msgs ros-humble-std-srvs ros-humble-rosgraph-msgs
```

If rosdep has never been initialized, run `sudo rosdep init` once. Then:

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/PROYECTO-VNT
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select sakhir_gap_controller --symlink-install
source install/setup.bash
python3 -c 'import gym, f110_gym, numpy, yaml, PIL, xacro, rclpy; print("Python dependencies available")'
ros2 pkg prefix f1tenth_gym_ros
ros2 pkg prefix robot_state_publisher
```

Run commands from the same Python environment used to install F1TENTH Gym.
The robot visuals require the simulator's `launch/ego_racecar.xacro`, either
in its source directory or installed package. The four-car runner loads these
project maps directly, without editing the original simulator's `sim.yaml`:

- `maps/Sakhir_map.png` and `.yaml` for `clean`.
- `maps/part2/final-run/Sakhir_obstacles.png` and `.yaml` for `obstacles`.

## 2. Open the simulator and controllers

Stop previous simulator and controller processes with Ctrl+C. Do not run
another process publishing commands to these cars.

Terminal 1, without obstacles:

```bash
cd ~/PROYECTO-VNT
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
source ~/PROYECTO-VNT/install/setup.bash
python3 scripts/four_cars/four_car_race.py --map clean --speed 3.0 --rviz
```

For the obstacle run, use this command instead, in a fresh simulation:

```bash
python3 scripts/four_cars/four_car_race.py --map obstacles --speed 6.0 --rviz
```

The runner includes all four driving controllers. No separate controller
terminals are required. Wait for `CONTROLLERS_READY`; the race waits for the
start service. A requested speed outside the runner's allowed range fails
at startup. Use the demonstrated settings above for reproduction.

## 3. Open four compact lap counters

Run each block in its own terminal. Each counter shows completed laps,
measured speed, total simulation race time, current lap time and completed
lap times. The current `LAP` number differs from the number of completed laps.

Terminal 2, blue:

```bash
source /opt/ros/humble/setup.bash
python3 ~/PROYECTO-VNT/scripts/four_cars/lap_monitor.py --car blue
```

Terminal 3, orange:

```bash
source /opt/ros/humble/setup.bash
python3 ~/PROYECTO-VNT/scripts/four_cars/lap_monitor.py --car orange
```

Terminal 4, green:

```bash
source /opt/ros/humble/setup.bash
python3 ~/PROYECTO-VNT/scripts/four_cars/lap_monitor.py --car green
```

Terminal 5, purple:

```bash
source /opt/ros/humble/setup.bash
python3 ~/PROYECTO-VNT/scripts/four_cars/lap_monitor.py --car purple
```

## 4. Follow the group with the camera

Terminal 6:

```bash
source /opt/ros/humble/setup.bash
python3 ~/PROYECTO-VNT/scripts/four_cars/group_camera.py
```

In RViz, keep Global Options > Fixed Frame set to `map`. Open Panels > Views,
choose `Orbit`, set Target Frame to `four_car_group`, and Distance to `20`.
The group frame follows the mean position of all four vehicles. This changes
the camera only. A start/finish marker identifies the lap-counting line;
each vehicle's trajectory clears when that vehicle completes a lap.

## 5. Record data before starting

Terminal 7, without obstacles:

```bash
bash ~/PROYECTO-VNT/scripts/four_cars/record_four_cars.sh clean
```

For the obstacle scenario, use this instead:

```bash
bash ~/PROYECTO-VNT/scripts/four_cars/record_four_cars.sh obstacles
```

Wait until rosbag is recording and subscribed. Record the screen separately
using your screen recorder; rosbag records ROS messages, not video.

## 6. Start and finish the race

Terminal 8, after data and screen recording are ready:

```bash
source /opt/ros/humble/setup.bash
ros2 service call /four_car/start std_srvs/srv/Trigger '{}'
```

`ALL_THREE_OVERTAKES_CONFIRMED` confirms the initial maneuver only. Wait for
`RESULT: COMPLETE` and all four counters at `10/10`. The report must indicate
`full_race_success: true`. A short check or a failed run is not ten-lap evidence.
Cars that finish first continue following until all four have completed.

Capture the results, stop the screen recording, then press Ctrl+C in the
bag recorder and wait for it to close. Finally stop the runner and auxiliary
terminals. Restart the simulator for a new run to restore poses and counters.
If `FAILED` appears, retain `report.json` and the events for diagnosis.

## 7. Find recordings and export CSV

- Reports, events and individual lap CSVs:
  `~/f1tenth_runs/four_cars/<clean-or-obstacles>/<timestamp>/`.
- ROS bag folders: `~/f1tenth_runs/bags/four_cars/<scenario>_<timestamp>/`.
- Motion/command CSV destination used in this project:
  `~/f1tenth_runs/csv/four_cars/<scenario>_<timestamp>/`.

Example for the published obstacle recording, after downloading its database
and metadata together into the indicated bag directory:

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
source ~/PROYECTO-VNT/install/setup.bash
cd ~/PROYECTO-VNT
ros2 bag info "$HOME/f1tenth_runs/bags/four_cars/obstacles_20261203_171957"
python3 scripts/analysis/export_motion_csv.py \
  "$HOME/f1tenth_runs/bags/four_cars/obstacles_20261203_171957" \
  "$HOME/f1tenth_runs/csv/four_cars/obstacles_20261203_171957"
```

For a new run, replace both recording names with its actual folder name.
The exporter refuses to overwrite an existing output directory. It exports
eight odometry/command CSVs. Full LiDAR data remains in the bag.

Upload `metadata.yaml`, all `.db3` files and a `csv` subfolder to a separate
Drive folder per scenario. Keep metadata and databases together. Share with
Anyone with the link / Viewer and check downloads before deleting local data.
Screen videos are uploaded separately to YouTube. Large bags and generated
outputs are external data, not source dependencies for running the simulator.

## 8. Timing and files

Physics uses 0.01 s steps. Sensors publish at 20 Hz by default. A VM may run
slower than real time; recorded video duration and simulation lap time can
differ. Reports retain simulation and wall-clock times. The compact counters
show simulation time. CSV receipt timestamps and message-header timestamps
may also use different clocks; `elapsed_s` is not a lap counter.

| File | Purpose |
| --- | --- |
| `four_car_race.py` | Four-car ROS bridge, controllers, start service and reporting |
| `sakhir_four_gap.py` | Included V5 navigation controller adapted for four nodes |
| `race_core.py` | Formation, race phases, pass checks and lap counting |
| `race_visuals.py` | Vehicle models, finish line, trajectories and telemetry |
| `four_cars.rviz` | RViz configuration |
| `lap_monitor.py` | Read-only compact terminal counters |
| `group_camera.py` | Camera target frame for the group |
| `record_four_cars.sh` | ROS data recorder |
| `test_race_core.py` | Logic checks; not a substitute for simulator validation |

Run the logic checks with:

```bash
cd ~/PROYECTO-VNT/scripts/four_cars
python3 -m unittest test_race_core -v
```

The included controller is already adapted; no installer needs to copy it
from another local checkout. The original one- and two-car controllers remain
separate. The scripts run directly with Python and do not require additional
`ros2 run` entry points.
