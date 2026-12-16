# Replacement ESP32 board: bring-up checklist (llc 0.4.0, IMU, SLAM)

For the new Maker-ESP32-Pro (the old one lost its USB-C jack on 2026-12-03). Nothing here has run on
hardware yet: the firmware compiles and the ROS side was tested against `tools/fake_llc.py` only.
Do the steps in order and stop at the first one that fails.

## 1. Pull and build (PC and Jetson)

- PC: `cd E:\Projects\rover1 && git pull`. In VS Code PlatformIO select **env:llc** and **Build**. The first
  build downloads the Adafruit BNO08x library (and Adafruit BusIO / Unified Sensor).
- Jetson: `cd ~/rover1 && git pull && cb`.
- Jetson, once: `sudo apt install ros-humble-robot-localization` (only for the optional EKF).

## 2. USB and udev (Jetson)

```bash
lsusb                       # expect 1a86:7523 (CH340) or 1a86:55d4 (CH9102)
ls -l /dev/rover1_llc       # must point at ttyUSB0 (or similar)
```
If `/dev/rover1_llc` is missing, the new board has another USB chip: get its IDs with
`udevadm info -q property -n /dev/ttyUSB0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID'`, add a line to
`/etc/udev/rules.d/99-rover1.rules` (and `ros2/src/rover1_bringup/udev/99-rover1.rules`), then
`sudo udevadm control --reload && sudo udevadm trigger`.

## 3. First flash: the whole image

A new board has its own bootloader and partition table, so write everything once:
```powershell
scp E:\Projects\rover1\firmware\.pio\build\llc\firmware.factory.bin E:\Projects\rover1\tools\flash_llc.sh steve@192.168.1.131:~
```
```bash
bash ~/flash_llc.sh ~/firmware.factory.bin      # written at 0x0; later updates use firmware.bin as before
```
Also check the new board's DIP switch SW1 connects GPIO 12/14/15/17 to the motor drivers (rover_hw.h).

The script prints the board's replies. Expect `I,rover1 llc,0.4.0,...,imu=0x4A` (or `0x4B`) and
`A,imu=ok,addr=0x4A,...`. `imu=none` means no IMU on the bus: check 3V3 / GND / SDA (GPIO 21) / SCL (GPIO 22).

## 4. Battery calibration

The divider ratio is saved in the board's flash, so the new board starts at the nominal ratio. With
miniterm (`miniterm /dev/rover1_llc 115200`, then `T 0`): measure the pack with a meter and send
`B CAL <volts>`. Send `T 20` before you leave.

## 5. Rover and IMU (Jetson)

Bring-up as in `BRINGUP.md` (wheels off the ground first). Then, rover level on the floor and still:
```bash
ros2 launch rover1_bringup rover1.launch.py          # T1
ros2 topic hz /imu                                    # about 50 Hz
ros2 topic echo /imu --once
```
- `linear_acceleration.z` about **+9.8**, x and y near 0. About -9.8 means the board is upside down:
  set `rpy="${pi} 0 0"` on `imu_joint` in `rover1.urdf.xacro`.
- Lift the front by hand: `linear_acceleration.x` goes positive. Lift the left side: `y` goes positive.
  If the wrong one changes, or it goes negative, the chip axes are not as assumed (X forward, Z up):
  fix the rotation in `imu_joint`.
- Turn left on the spot (`angular.z: 0.5` on /cmd_vel): `angular_velocity.z` about **+0.5**.
- The IMU position in the URDF (`imu_x/y/z`) is a guess; measure it if convenient (it hardly matters in 2D).

## 6. Optional: EKF (wheels + IMU)

```bash
ros2 launch rover1_bringup rover1.launch.py ekf:=true
ros2 topic hz /odometry/filtered        # about 30 Hz
ros2 run tf2_ros tf2_echo odom base_footprint
```
Spin on the spot 360 degrees and back: the EKF heading should come back closer to 0 than `/odom` alone.

## 7. Lidar height, then SLAM

- Measure the floor to the middle of the lidar's scan window and set `laser_z` in `rover1.urdf.xacro`
  (now a guess of 0.235 m). Then `cb` on the Jetson.
- Follow `SLAM.md`. The lidar and slam_toolbox now start together with
  `ros2 launch rover1_bringup slam.launch.py` (it passes `use_sim_time:=false`, the likely cause of the
  "Frame [map] does not exist" error last time).
