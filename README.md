# chassis_description 2.1.0 (ROS 2 Jazzy + Gazebo Harmonic)

This package has a four-wheel skid-steer robot with a 360° lidar, SLAM mapping and Nav2 navigation. Its default world is now **the college floor** (the Department of Mechatronics Engineering, 2nd floor), rebuilt from the reference pictures. Every launch opens **Gazebo and RViz together**.

![college world](docs/college_overview.png)

![pictures vs Gazebo](docs/college_vs_pictures.png)

## Quick start

| I want to… | Command |
|---|---|
| **Navigate by clicking arrows** (college map included) | `ros2 launch chassis_description navigation.launch.py` |
| **Make a map** with the keyboard | `ros2 launch chassis_description mapping.launch.py`, then teleop and `save_map` (section 3) |
| Navigate while building the map | `ros2 launch chassis_description navigation.launch.py slam:=true` |
| Automatic tour of the floor | `ros2 run chassis_description patrol` (with navigation running) |
| Use the old house world | add `world:=house.world` to any launch command |
| Only the simulation | `ros2 launch chassis_description gazebo.launch.py` |
| Only the robot model in RViz | `ros2 launch chassis_description display.launch.py` |

## 1. Install (once)

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander ros-jazzy-nav2-map-server \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-robot-state-publisher ros-jazzy-rviz2
```

## 2. Build

```bash
cd ~/bot_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select chassis_description
source install/setup.bash
```

## 3. Mapping

**Terminal 1**: Gazebo, RViz and SLAM:
```bash
ros2 launch chassis_description mapping.launch.py
```
**Terminal 2**: drive with the keyboard:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Press `z` 3 or 4 times first to slow down. Then use `i` forward, `,` back, `j`/`l` turn, `k` stop. Drive down the main corridor to the stair hall, back to the lobby, up the Tinkerers' Lab corridor and down the water-cooler corridor, then come back to the start so SLAM can close the loop. The map grows in RViz as you drive.

A ready-made map of the college floor (`maps/college_map.yaml`) is already included, so you only need mapping if you change the world.

**Terminal 3**: save the map:
```bash
source ~/bot_ws/install/setup.bash
ros2 run chassis_description save_map            # saves as <world>_map (college_map, house_map ...)
ros2 run chassis_description save_map my_map     # or under another name
```
`save_map` writes the map into the installed package, so navigation uses it straight away with no rebuild. It also writes it into `src/chassis_description/maps`, so it survives your next build.

## 4. Navigation

Close the mapping and teleop terminals first, because teleop's stop commands override Nav2. Then:
```bash
ros2 launch chassis_description navigation.launch.py
```
Gazebo and RViz open together. Nav2 starts about 8 s later. Wait until the coloured costmaps appear in RViz, about 20 to 30 s on WSL.

1. Click **Nav2 Goal**, then click-drag on the map: click where to go, and drag to set the direction to face.
2. A green path appears and the robot drives there. To stop it, click **Cancel** in the Navigation 2 panel.
3. If the robot ever shows in the wrong place, click **2D Pose Estimate** and click-drag where it really is.

If no saved map exists, navigation automatically switches to SLAM, so the map is built while the robot drives.

To use a map saved under another name: `ros2 launch chassis_description navigation.launch.py map:=/full/path/to/my_map.yaml`

To send the robot on a tour (second terminal):
```bash
source ~/bot_ws/install/setup.bash
ros2 run chassis_description patrol           # once
ros2 run chassis_description patrol --loop    # until Ctrl+C
```
On the college floor the tour goes: Department sign → stair hall → Faculty Room 217 → lift (lobby) → Tinkerers' Lab → water cooler → end of the water-cooler corridor → NB-208 Robotics & Mechatronics Research Lab → start. It picks the tour of whichever world Gazebo is running (`chassis_description/world_info.py`).

### Launch options

| Option | Default | Meaning |
|---|---|---|
| `world:=` | `college.world` | also `house.world`, `farm_obstacles.world`, `farm.world` |
| `x:= y:= yaw:=` | `auto` | where the robot spawns. `auto` = the world's start point (college: 2, 0, 0; house: -6, 0, 0) |
| `rviz:=` | `true` | open RViz |
| `headless:=` | `false` | `true` = Gazebo without its window (for slow PCs) |
| `slam:=` | `false` | navigation only: build the map while navigating |
| `map:=` | `auto` | navigation only: which saved map. `auto` = `maps/<world>_map.yaml` |

## 5. Tested

This exact package was run in Gazebo Harmonic 8.10, Nav2 1.3.13 and RViz (ROS 2 Jazzy):

| Test | Result |
|---|---|
| College world: `navigation.launch.py` + `patrol` (9 stops, about 130 m) | 9 / 9 reached, 0 recoveries, no errors; AMCL still within 8 cm of the true pose at the end |
| College world: `mapping.launch.py` | Gazebo and RViz open together, map builds, `save_map` saves it as `college_map` |
| House world: `navigation.launch.py world:=house.world` | robot starts at (-6, 0), `house_map` loaded, goal reached |
| Signs, posters and floor tiles in Gazebo | all textures load and read correctly (see the comparison picture above) |

Note for SLAM navigation (`slam:=true`): goals must be inside the part of the map already built. The corridors are long (the lidar sees 12 m), so send goals a bit at a time, or use the included map.

## 6. How it's set up

**Robot (`urdf/chassis.urdf`)**
- 4-wheel skid steer with a 2D lidar at 0.17 m, 360°, 12 m range, 10 Hz.
- Its wheelbase equals its track width (0.40 m), so with equal grip in every direction it couldn't turn. The wheels slide sideways more easily than they roll (`fdir1`, mu 0.12 sideways / 1.0 rolling), use sphere contacts, and have an effective track width of 0.50 m. It now turns at 90 to 104 % of the commanded rate.
- Odometry is the exact pose from Gazebo, so maps don't drift. Map coordinates are the same as Gazebo coordinates.

**Nav2 (`config/nav2_params.yaml`)**

| Part | Setting |
|---|---|
| Global planner | NavFn on the map only, with wide, gentle inflation (0.70 m), so paths stay in the middle of corridors and doors |
| Controller | MPPI with the real 0.63 × 0.50 m footprint. Max 0.4 m/s forward, 0.25 m/s reverse, 1.0 rad/s |
| Local costmap | 4 × 4 m, lidar obstacle layer, 0.55 m inflation |
| Recovery | `behavior_trees/navigate_to_pose_recover.xml` always backs up, clears costmaps, spins and waits before giving up |
| Localization | AMCL on a saved map (starts at the spawn point) or slam_toolbox |
| Safety | collision_monitor (Nav2 → `cmd_vel_smoothed` → collision_monitor → `/cmd_vel`) |

**World (`worlds/college.world`, the default)**

The 2nd floor of the Department of Mechatronics Engineering, rebuilt from the 19 reference pictures:

![college map](docs/college_map.png)

| Area | What's in it (picture) |
|---|---|
| Main corridor (26 × 3 m), robot start at its lobby end | Bench, *Our Recruiters* board and Mechatronics poster (05, 19); NB-208 Robotics & Mechatronics Research Lab; Faculty Room 217 (03); tall glass display cabinets with the red *15:29 MECHATRONICS* clock, low cabinets and a shelf unit (01, 04); doors, windows, notice board, CCTV signs, plants, fans and ceiling beams (02, 07) |
| Stair hall | *Department of Mechatronics Engineering* sign (06); stairs up behind a yellow/black barrier, stairs down behind a parapet, red pillar, tall window, fire alarm and fire exit sign (08, 09, 10) |
| Lobby | Hanging *2 → Faculty Student, Fire Exit, Lift* sign (11, 12); lift and fire exit (12); *Learn. Build. Innovate.* and *Think like an engineer* banners; Vision / Mission posters; grey mats; plants (11, 13, 14) |
| Water-cooler corridor | Water cooler and sign, small black table, fire exit sign, fire extinguisher box, *Every small step…* banner (15, 16) |
| Tinkerers' Lab corridor | Tinkerers' Lab doors and sign, posters, notice board, plants, orange *Engineers turn ideas into reality* banner (17, 18) |

- Room doors and the lift are closed and the stairs are fenced off, so the robot drives in the corridors, lobby and stair hall. Openings are 2.5 to 3 m wide.
- Everything the robot could hit reaches the floor, so the lidar sees it. Signs, beams, fans and lights are visual only.
- To change it, edit `tools/generate_college_world.py` and run `python3 tools/generate_college_world.py`. It rewrites the world, its sign textures (`textures/college/`) and its map (`maps/college_map.*`). Then rebuild.

**Other worlds**: `house.world` (16 × 12 m house, `tools/generate_house_world.py`, map `house_map`), `farm_obstacles.world`, `farm.world`. Pick one with `world:=house.world`. The start point, map and patrol tour follow the world automatically.

**Package layout**
```
chassis_description/
├── launch/          navigation, mapping, gazebo, display
├── urdf/            robot
├── worlds/          college.world (default), house.world, farm_obstacles.world, farm.world
├── textures/college sign, poster and floor pictures used by college.world
├── maps/            college_map, house_map (.yaml / .pgm, ready to navigate)
├── config/          nav2_params.yaml, mapper_params_online_async.yaml, bridge.yaml
├── behavior_trees/  navigate_to_pose_recover.xml
├── rviz/            navigation.rviz, mapping.rviz, gazebo.rviz, chassis.rviz
├── chassis_description/  patrol.py, save_map.py, world_info.py (start points + tours), odom_sim.py
├── tools/           world generator scripts
└── docs/            pictures
```

## Topics

| Topic | Type |
|---|---|
| `/cmd_vel` | geometry_msgs/Twist |
| `/scan` | sensor_msgs/LaserScan |
| `/odom` | nav_msgs/Odometry |
| `/tf` | odom → base_footprint (Gazebo), map → odom (AMCL or slam_toolbox) |
| `/joint_states` | the four wheel joints |
| `/map` | nav_msgs/OccupancyGrid |
| `/plan` | the global path |

## Troubleshooting

- **Strange jumps, or two robots**: an old Gazebo is still running. Run `pkill -9 -f "gz sim"; pkill -9 -f rviz2; pkill -9 -f ros2`, then launch again.
- **Black Gazebo window or no lidar (WSL)**: run `export LIBGL_ALWAYS_SOFTWARE=1` before launching, or use `headless:=true`.
- **RViz prints `rviz/glsl120/indexed_8bit_image.vert`**: harmless, it comes from software graphics. The map still draws.
- **The robot doesn't move after a Nav2 Goal**: close teleop. If the panel shows *Cancel Accumulation*, click it to leave waypoint mode.
- **A goal fails**: goals inside furniture or against a wall can't be reached. Click in open (white) space.
- **The robot is in the wrong place on the map**: use **2D Pose Estimate**.
- **Nav2 is slow to start on WSL**: wait 20 to 30 s for the costmaps before sending goals.
- Check the data flow: `ros2 topic hz /scan`, `ros2 run tf2_tools view_frames`.
