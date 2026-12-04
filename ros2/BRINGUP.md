# rover1 first bring-up on real hardware

Run on the Jetson (`ssh steve@192.168.1.131` or a terminal on it). **Wheels off the ground for the whole
checklist**: put the rover on a box so both drive wheels spin freely.

Works with llc firmware v0.1.0 or v0.2.0 (v0.2.0 only adds the camera tilt commands; the driver ignores them).

Expected numbers used below (wheel 87.6 mm, separation 221 mm, 3960 counts/rev):

| Command | Each wheel | counts/s | rpm |
| :--- | :--- | :--- | :--- |
| `linear.x: 0.1` (m/s) | both forward, 2.28 rad/s | ~1440 | ~22 |
| `angular.z: 0.5` (rad/s) | left backward, right forward, 1.26 rad/s | ~795 | ~12 |

## 0. Before powering

- Battery charged, ESP32 board powered from the LiPo, USB cable from the ESP32 board to the Jetson.
- Motors failed intermittently once (suspected loose connection): wiggle the motor and battery leads at the
  board's screw terminals and tighten them.
- Hand on the battery switch / plug for the first motor test.

## 1. Find the board and install the udev rule

```bash
lsusb                                   # look for 1a86:7523 (CH340) or 1a86:55d4 (CH9102)
ls -l /dev/ttyUSB* /dev/ttyACM*         # which port it got
udevadm info -q property -n /dev/ttyUSB0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL'
```

If `lsusb` shows the chip but no `/dev/ttyUSB*` appears, Ubuntu's braille driver grabbed it (common with
CH340 on 22.04): `sudo apt remove brltty`, then unplug and replug.

If the IDs are not `1a86:7523` or `1a86:55d4`, edit `src/rover1_bringup/udev/99-rover1.rules` to match.

```bash
cd ~/ros2_ws
sudo cp src/rover1_bringup/udev/99-rover1.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/rover1_llc                   # should point to ttyUSB0 (or similar)
groups | grep dialout || { sudo usermod -aG dialout $USER; echo "log out and back in, then continue"; }
```

## 2. Raw serial check, no ROS (motors stay off)

```bash
stty -F /dev/rover1_llc 115200 raw -echo
timeout 3 cat /dev/rover1_llc
```

You should see `I,...` once (opening the port can reset the ESP32) and then `T,...` lines.
If only `I` shows and no `T` lines, telemetry is off; that's fine, the ROS driver turns it on.
Ctrl-C if needed. Close any VS Code / PlatformIO serial monitor that holds the port.

## 3. Launch with the real hardware

The packages are already built in `~/ros2_ws`. If you pulled new code, rebuild first:
`cd ~/ros2_ws && colcon build --symlink-install`.

Terminal 1:
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch rover1_bringup rover1.launch.py          # real hardware is the default (use_mock_hardware:=false)
```

Good signs in the log: `ESP32: I,llc,0.x.0,...`, then both controllers `configured and activated`.
If it says no telemetry within 5 s, check step 2 again.

Terminal 2 (leave running, every command below in terminal 3):
```bash
source ~/ros2_ws/install/setup.bash
ros2 control list_hardware_interfaces    # left/right_wheel_joint/velocity [claimed]
ros2 topic hz /joint_states              # ~50 Hz
```

## 4. Encoder check, motors off

With the launch running and no `/cmd_vel`, turn each wheel **forward by hand** (the way it turns when the
rover drives forward), about one turn.

```bash
ros2 topic echo /joint_states --field position
```

- Each wheel's position must **increase** by about 6.3 rad per turn (2 pi).
- If one goes down, that encoder's direction is wrong (`RIGHT_ENC_INVERT` / `LEFT_ENC_INVERT` in `rover_hw.h`).
- If the wrong joint moves, the left and right wheels are swapped.

## 5. Drive forward

Mark each tyre with tape. This sends 0.1 m/s for 5 s, then stops (cmd_vel timeout):

```bash
ros2 topic pub -r 10 -t 50 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

While it runs, in another terminal: `ros2 topic echo /joint_states --field velocity`

- Both wheels turn **forward**, at the same speed, about 22 rpm (just under 2 turns in 5 s).
- `/joint_states` velocity about **2.28 rad/s** on both (within ~10 %).
- After it stops: `ros2 topic echo --once /odom --field pose.pose.position` gives x about **0.5 m**, y near 0.

For a speed check by eye: `-t 200` (20 s) should give about 7.3 turns of the tape mark.

Reverse: `ros2 topic pub -r 10 -t 50 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.1}}"` - both
backward, odom x goes back toward 0.

## 6. Turn

```bash
ros2 topic pub -r 10 -t 50 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

- Positive z is a **left** (counter-clockwise) turn: **left wheel backward, right wheel forward**, ~12 rpm.
- `/joint_states` velocity about -1.26 (left) and +1.26 (right) rad/s.
- `/odom` orientation changes by about 2.5 rad of yaw over the 5 s.

## 7. Stop behaviour

- Start the forward command with a large count (`-t 1000`), then Ctrl-C it: wheels stop within ~0.5 s.
- With the wheels turning, Ctrl-C the launch in terminal 1: the ESP32 watchdog stops them within ~0.3 s.

## 8. Keyboard teleop (optional)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Press `z` a few times first to lower the speed. `i` forward, `j`/`l` turn, `k` stop.

## What to report back

- IDs from `lsusb` and whether `/dev/rover1_llc` appeared.
- For steps 4 to 6: direction right or wrong for each wheel, the `/joint_states` velocities, and the odom
  x / yaw after the run.
- Any `No telemetry`, `ESP32 error` or `Serial read failed` lines from terminal 1.

## Troubleshooting

| Symptom | Likely cause |
| :--- | :--- |
| `Permission denied` on the port | not in `dialout` yet: log out and in |
| `Device or resource busy` | a serial monitor or `cat` still has the port open |
| Both wheels backward on forward command | both motor directions inverted in `rover_hw.h`, or the URDF wheel axes |
| One wheel backward | that motor's `*_MOTOR_INVERT` in `rover_hw.h` |
| Wheels spin but `/odom` doesn't move | encoder wiring or `*_ENC_INVERT`; check step 4 |
| Motors cut out and come back | loose lead or battery sag: check the terminals; log shows mode `W` if the watchdog fired |
| Odom distance off by a constant ratio | adjust `wheel_radius`, but do the floor calibration in `README.md` first |
