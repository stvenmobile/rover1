# rover1 first SLAM map (keyboard teleop)

Two machines, and both prompts say `steve@rover1`, so check the IP:

| Where | How to get there | What runs there |
| :--- | :--- | :--- |
| **Jetson** (192.168.1.131) | `ssh steve@192.168.1.131` from Windows PowerShell, one window per terminal (T1 to T5) | Steps 1, 2, 3, 5, 6: rover, lidar + SLAM, keyboard teleop, map saving |
| **VM** (192.168.1.146) | Remote Desktop (mstsc) to the VM, open a terminal | Step 4 only: RViz |

To tell them apart: `hostname -I` prints 192.168.1.131 (or .130) on the Jetson and 192.168.1.146 on the VM.
The VM needs nothing in its home folder; it only needs ROS (already installed) to run `rviz2`.

Do the steps in order and stop at the first one that fails.

Before the first run after a `git pull`: `cd ~/rover1 && git pull && cb` (the workspace is
`~/rover1/ros2`; `~/ros2_ws` is obsolete).

## 1. Rover (Jetson, T1)

```bash
ros2 launch rover1_bringup rover1.launch.py
```
With the IMU working (llc 0.4.0) you can fuse it into the odometry instead (needs
`sudo apt install ros-humble-robot-localization` once):
```bash
ros2 launch rover1_bringup rover1.launch.py ekf:=true
```
Without the EKF, wheel odometry alone is fine for a first map.

## 2. Check TF before starting SLAM (Jetson, T3)

```bash
ros2 run tf2_ros tf2_echo base_footprint laser     # Ctrl-C after a few lines
```
Expect `Translation: [-0.035, 0.000, 0.235]` (0.235 is a guess for the rebuilt chassis: measure floor
to the middle of the lidar's scan window and put it in `laser_z` in `rover1.urdf.xacro`).
If it says **frame laser does not exist**, T1 is running an old build: `cb`, then restart T1.

Also check odometry TF:
```bash
ros2 run tf2_ros tf2_echo odom base_footprint     # must print a transform, not an error
```

## 3. Lidar and slam_toolbox (Jetson, T2)

```bash
ros2 launch rover1_bringup slam.launch.py
```
This starts the RPLidar A1 driver (`/dev/rplidar`, frame `laser`) and slam_toolbox with
`use_sim_time:=false`. If the lidar already runs in another terminal, add `lidar:=false`.

**Why `use_sim_time:=false` matters.** On Humble, slam_toolbox's own `online_async_launch.py` defaults to
`use_sim_time:=true`, so slam_toolbox waits for a `/clock` topic that nothing publishes. It then never
creates the `map` frame and drops every scan, which is the "Frame [map] does not exist" error from last
time. `slam.launch.py` always passes false. (Running slam_toolbox by hand? Add `use_sim_time:=false`.)

Within a few seconds T2 should log `Registering sensor: [Custom Described Lidar]`. Check (T4):
```bash
ros2 run tf2_ros tf2_echo map odom      # must print a transform
ros2 topic hz /map                      # a message every few seconds
```

If T2 keeps printing `Message Filter dropping message: frame 'laser'`, a TF link is missing: go back to step 2.

## 4. RViz (VM)

In a terminal on the VM desktop, first check it sees the rover (T1 and T2 running on the Jetson):
```bash
hostname -I                             # 192.168.1.146
ros2 topic list | grep -E 'scan|map|odom'
```
If the list is empty, check `echo $ROS_DOMAIN_ID` gives the same value (or nothing) on both machines. Then:
```bash
rviz2
```
- Global Options, Fixed Frame: `map`
- Add **Map**, topic `/map`, Durability Policy **Transient Local**
- Add **LaserScan**, topic `/scan`, Reliability Policy **Best Effort**, Size 0.03
- Add **RobotModel**, Description Topic `/robot_description`, Durability Policy **Transient Local**
- Add **TF** (optional, shows map, odom, base_footprint, laser)

If RViz shows "extrapolation into the future" or scans flicker, the two clocks differ. Compare
`date +%T.%N` on both machines. Both should be within a few ms; `sudo apt install chrony` on both fixes it.

When it works, File > Save Config As `~/rover1_slam.rviz` so next time it's `rviz2 -d ~/rover1_slam.rviz`.

## 5. Drive with the keyboard (Jetson, T4)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
It publishes plain Twist on `/cmd_vel`, which the rover launch already remaps to the drive controller.
Keys: `i` forward, `,` back, `j`/`l` turn on the spot, `u`/`o` forward arcs, `k` stop. The window must
have keyboard focus.

**Slow it down first:** press `z` six times (speed about 0.27 m/s, turn about 0.53 rad/s). Press `x` /
`c` to change only linear / only angular speed.

Mapping tips:
- Drive slowly and turn slowly. The A1 scans at about 7 Hz, so fast turns smear the map.
- Start facing a feature-rich area (furniture, corners). Long blank corridors confuse the matcher.
- Drive a loop and come back past the start. slam_toolbox then closes the loop and straightens the map.
- If the map tears or doubles, stop, let it settle, and turn back toward a part already mapped.

## 6. Save the map (Jetson, T5)

```bash
sudo apt install -y ros-humble-nav2-map-server       # once
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/first_map              # first_map.pgm + .yaml, for Nav2
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/steve/maps/first_map'}"                            # pose graph, to keep mapping later
```

## What to report back

- The `tf2_echo base_footprint laser` result from step 2 (and whether the sed was needed).
- Whether `/map` appears in RViz.
- A screenshot of the map after a loop, plus anything odd (walls doubled, map rotating when the rover turns).
  A rotating or smeared map while turning on the spot usually means `wheel_separation` or the lidar yaw is off.
