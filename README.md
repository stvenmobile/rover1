# rover1

A two-wheel differential-drive robot with a Jetson Orin Nano and an ESP32 motor controller.

**Status (2026-12-04):** all the hardware is built and working. The rover drives from ROS 2
(`cmd_vel` in, wheel odometry out), the lidar publishes `/scan`, the battery is monitored, and a web
page on the Jetson shows the camera and drives the rover. Mapping and navigation are in progress, with
RViz on a separate Ubuntu workstation.

| Goal | Status |
| :--- | :--- |
| Drive from ROS 2 as a standard differential-drive robot | **working**, odometry floor-calibrated |
| Gamepad and keyboard teleop | **working** (Logitech F710) |
| Camera web page with driving, camera tilt and battery | **working**, see [Web page](#web-page) |
| Lidar mapping (slam_toolbox) and navigation to named places (Nav2) | **in progress** |

Each item below is described as **working**, **in progress** or **planned**. Only working items have
been tested.

---

## Hardware

| Part | Details | Status |
| :--- | :--- | :--- |
| Main computer | NVIDIA Jetson Orin Nano Super dev kit 8 GB, JetPack 6.2.1, Ubuntu 22.04, ROS 2 Humble | working |
| Motor controller | emakefun Maker-ESP32-Pro (ESP32-D0WD-V3, 4 MB flash, CH340 USB serial to the Jetson as `/dev/rover1_llc`), schematic in `docs/` | replacement board on order (2026-12); llc firmware 0.4.0 (adds the IMU) ready, not flashed yet |
| Motor drivers | RZ7889 H-bridges on the board (3 A continuous, 18 V max) | working |
| Motors | 2x JGB37-520, 12 V, 110 rpm, 90:1 gearbox, Hall encoders (11 pulses/rev) | working |
| Wheels | 2x 87.6 mm rubber drive wheels (221 mm apart, centre to centre), rear caster | working |
| Lidar | Slamtec RPLidar A1 on the printed Jetson/lidar deck (`/dev/rplidar`, `/scan` at about 7 Hz) | working |
| Camera | Wide-angle IMX219 module on the Jetson's CSI port, mounted upside down (flipped in software) | working |
| Camera tilt | Corona DS-929MG servo on header JP14 (jack 33, GPIO 33), v6.3 cradle with a 608ZZ pivot. Level at 1500 us, -30..+40 deg | working |
| Battery monitor | 100k/22k divider from VIN to GPIO 32 (jack 32), calibrated with `B CAL` | working |
| Power | 3S LiPo feeds the ESP32 board (motors, 5 V servo rail); 19 V buck-boost regulator for the Orin (about 5 W idle) | working |
| Gamepad | Logitech F710 in X mode (MODE light off), receiver on the Jetson | working |
| Workstation | Ubuntu 22.04 VM with ROS 2 Humble desktop for RViz, same network and `ROS_DOMAIN_ID` | working |

### Chassis

The chassis is 3D printed. It comes from **Weddell 2: Differential drive robot powered by ROS**
by Thingiverse user *pokpong* ([thing:3787601](https://www.thingiverse.com/thing:3787601)),
in the remix **Modified Weddell 2 robot for ROS/RPi4** by *jbowling* (Jason Bowling,
[thing:4697812](https://www.thingiverse.com/thing:4697812)). The remix changes the motor plate
for low-cost gear motors with encoders; Jason Bowling's
[build write-up](https://medium.com/swlh/building-an-inexpensive-3-d-printed-ros-robot-625ac7766f4a)
has assembly notes.

Parts are printed individually from the STL files in `hardware/cad/` (the old composite
`rover1.3mf` print file was removed; it is still in git history).

Each deck is two half-plates (98 x 196 mm each), joined where their straight-edge tabs overlap,
giving a deck about 196 mm square. The original design spaces the decks with 50 mm PCB standoffs.
The front and back "masks" (148 x 54.5 mm) fill the gap between two decks and carry sensors.

| Layer | Parts | Carries | Status |
| :--- | :--- | :--- | :--- |
| 1 (bottom) | `base_plate_v15` + `battery_holder_v5` (`hardware/cad/base/`), one piece each | Motors, battery and caster underneath; buck converter and ESP32 on top | rebuilt 2026-12-05 |
| 1 to 2 | `mask_pi_camera_modified` (front), `mask_template_modified` (back) | Camera at the front | built |
| 2 | `base_RaspberryPi_B` x2 | Jetson Orin Nano | built |
| 3 (top) | `deck_jetson_v4` + lidar plate (now `hardware/cad/legacy/`) | Jetson Orin Nano and RPLidar A1 | built |

The lidar sits 35 mm behind the axle with its scan plane 210 mm above the floor (the `laser` link in
the URDF). See `hardware/cad/legacy/README.md` for the deck versions (the current chassis is in `hardware/cad/chassis/`).

The bottom layer was redesigned after a crash on 2026-12-03 (a USB cable caught in a wheel and tore the
layers above off the old two-piece motor plate). The new base is one piece with stronger tabs; see
`hardware/cad/base/README.md` and the prototype build photos in `docs/build/prototype/base/`. Current build photos: `docs/build/chassis/`.

### Motor wiring (confirmed)

| Side | Board port | Driver | FI / BI pins | Encoder A / B |
| :--- | :--- | :--- | :--- | :--- |
| Left | E3 | U7 | GPIO 15 / 14 | GPIO 34 / 39 |
| Right | E2 | U8 | GPIO 17 / 12 | GPIO 35 / 36 |

- DIP switch SW1 must be ON: it connects GPIO 12/14/15/17 to the motor drivers.
- GPIO 12 is a boot strapping pin, so the firmware drives it LOW first thing at startup.
- GPIO 34–39 are input-only with no internal pull-ups; the encoders provide their own.
- All pins and drive-train constants live in one place: `firmware/lib/rover_hw/rover_hw.h`.

### Measured motor behaviour (motor_test, 2026-11-24, wheels off the ground, 12 V)

- **Directions:** forward means the caster is at the back. The left motor is wired reversed
  (inverted in software). The right encoder counts reversed (also inverted in software). Forward
  counts are positive on both sides.
- **PWM:** brake mode at 20 kHz, 10-bit. One driver input is held HIGH and the other is pulsed,
  so the motor alternates between drive and brake. Speed rises evenly from 30 % to 100 %.
  Coast mode (pulsing with the other input LOW) was erratic below about 70 %.
- **Encoders:** 3,960 counts per wheel turn (11 x 90 x 4 edges, using the ESP32's hardware pulse
  counter). Confirmed by hand: 10 turns = 39,586 counts. That is about 0.067 mm of travel per count.
- **Speed:** about 6,800 counts/s at 100 % (about 103 rpm, 0.46 m/s). The two motors match
  within about 3 %.

---

## Software

### ESP32 firmware (`firmware/`, PlatformIO)

One PlatformIO project, with one environment per program:

| Environment | Source | Purpose | Status |
| :--- | :--- | :--- | :--- |
| `motor_test` | `src/motor_test/` | Bench test: run each wheel, sweep PWM settings, read encoders | working (v1.0.11) |
| `llc` | `src/llc/` | Low-level controller used with ROS (see below) | v0.4.0 (IMU added, not run on hardware yet; 0.3.2 was working) |

Shared code is in `lib/rover_hw/` (pins, directions, PWM settings, drive-train constants).
Platform: pioarduino 55.03.39 (Arduino-ESP32 3.3.9 / ESP-IDF 5.5.4).

Build and upload from `firmware/` (or use the PlatformIO buttons in VS Code):

```
pio run -e motor_test -t upload
pio device monitor
```

The motor test prints its version and build time at startup. Commands: `l`/`r`/`b` run the left,
right or both wheels forward (capitals for backward), `+`/`-` change power, `w` sweeps both
wheels over all PWM frequencies and powers, `c` shows live encoder counts, and `?` lists the rest.

**Flashing without taking the rover apart.** The ESP32 stays plugged into the Jetson, so the usual
route is: in VS Code PlatformIO select **env:llc** and press **Build** (not Upload), copy
`firmware/.pio/build/llc/firmware.bin` and `tools/flash_llc.sh` to the Jetson with scp, stop the rover
launch, and run `bash ~/flash_llc.sh`. It writes only the app partition, then prints the board's `I`,
`B` and `C` replies and turns telemetry back on. It needs `sudo apt install esptool` once (pip's
esptool install loops on Ubuntu 22.04's old pip).

### Low-level controller firmware (working)

`src/llc/main.cpp` v0.4.0. The full command list is in the file's header.

- Per-wheel speed control at 100 Hz: PI plus feedforward taken from the motor_test sweep.
- Watchdog: the motors stop if no `V` or `P` command arrives for 300 ms (adjustable with `W`).
- Telemetry at 50 Hz: `T,<ms>,<left count>,<right count>,<left c/s>,<right c/s>,<left %>,<right %>,<mode>*HH`.
- Text commands with an optional NMEA-style checksum (`*HH`), so they can also be typed by hand:
  `V <left> <right>` (counts/s), `P` (open-loop %), `S` stop, `Z` zero counts, `K` gains,
  `W` watchdog, `T` telemetry rate, `I` info.
- Camera tilt: `C <deg> [<deg/s>]` sets the tilt (0 = level, + = up, limited to -30..+40 deg),
  `C` alone reports it, `U <us>` sends a raw servo pulse (1000..2000 us) for calibration. The servo
  goes to 1500 us (level) at power-up.
- Battery: a `B,<mV>,<state>,<cutoff>` line once a second. Below 3.5 V/cell it warns; below 3.3 V/cell
  for 3 s it stops the motors until the pack recovers (`B OFF` overrides). `B` reports, `B CAL <volts>`
  calibrates against a meter.
- IMU (0.4.0): GY-BNO08X (BNO085) on I2C (SDA 21, SCL 22, 3.3 V; address 0x4A or 0x4B). A task on
  core 0 reads the game rotation vector, gyro and accelerometer at 100 Hz and the llc sends
  `Q,<ms>,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<acc>` at 50 Hz (`Q <ms>` changes it, `Q`
  alone reports its status). No IMU = no Q lines; the rest works as before. Needs the Adafruit BNO08x
  library, which PlatformIO downloads on the first build.
- New board: flash `firmware.factory.bin` once with `bash ~/flash_llc.sh ~/firmware.factory.bin`
  (bootloader + partitions + app), then `firmware.bin` as usual.
- By hand: `miniterm /dev/rover1_llc 115200` with the rover launch stopped. Send `T 0` to quiet the
  telemetry, and `T 20` before you leave, or the ROS driver won't start.

### Camera tilt mount (`hardware/cad/tilt/`)

v6.4 (2026-12-04). A frame screws onto the OUTSIDE of the front mask (between the two standoff columns)
through the two holes the old lens holder used; the camera sits 14.3 mm right of the mask centre (seen
from the front) on a cradle that pivots 19 mm in front of the mask. One side is driven by the servo
(DS-929MG through the frame window, tabs on M3 self-tapping screws). The other side turns in a 608ZZ
bearing pressed into the frame's right cheek; a printed hollow sleeve (`tilt_pivot_sleeve_v6.stl`) goes
through the bearing into a socket in the cradle and is held there by an M3 x 12 self-tapping set
screw driven up through the cradle's bottom ledge (no glue near the bearing), and a
screwdriver up to ~5.4 mm reaches the horn screw through it. The camera board mounts on standoffs on
the front of the cradle plate. `tilt_cover_v8.stl` is a protective hood that sits flush on the flat front
of `frame_level1_v7` (3 mm walls, no notches) and is held by two M3 socket-cap screws in counterbores:
M3 x 10 on the left (servo side), M3 x 25 on the right. Assemble
with the servo powered at 1500 us (level). `tilt_mount.py` generates `tilt_cradle_v6.stl`,
`tilt_frame_v6.stl`, `tilt_cover_v8.stl` and `tilt_pivot_sleeve_v6.stl` (the v6.4 build with the v8 cover) and checks clearances over the tilt
range (servo model from `hardware/vitamins/servo_DS-929MG_ref.stl`). The ribbon passes through a slot
in `mask_RaspberryPiCameraV2_tilt.stl` (removed in d809604; `git show d809604^:hardware/cad/deck/mask_RaspberryPiCameraV2_tilt.stl`). Older tilt and deck designs are in git history (kept locally in the git-ignored `hardware/prototypes/`).

### ROS 2 on the Jetson (`ros2/`)

The workspace is `~/rover1/ros2` on the Jetson (this repo is checked out at `~/rover1`). Packages:

| Package | What | Status |
| :--- | :--- | :--- |
| `rover1_hardware` | ros2_control hardware interface for the ESP32. Also `/camera_tilt` (Float32, deg) in, `/camera_tilt/state`, `/battery_state` and `/imu` (sensor_msgs/Imu, frame `imu_link`, llc 0.4.0+) out | working (IMU untested on hardware) |
| `rover1_bringup` | URDF, `diff_drive_controller` config (wheel radius 0.0411 m and separation 0.205 m, floor-calibrated), launch files, F710 teleop config, udev rules. `slam.launch.py` (lidar + slam_toolbox), optional EKF (`rover1.launch.py ekf:=true`, robot_localization) | working (SLAM/EKF launch untested on hardware) |
| `rover1_web` | The web page below | working |

```bash
cd ~/rover1 && git pull
cd ros2 && colcon build && source install/setup.bash
ros2 launch rover1_bringup rover1.launch.py              # add teleop:=joy for the F710
```

Guides: `ros2/README.md` (packages), `ros2/BRINGUP.md` (first bring-up and odometry calibration),
`ros2/SLAM.md` (first map), `ros2/WEB.md` (web page details).

Roadmap:
1. **Differential drive**: working.
2. **Lidar**: working (`rplidar_ros`, `/scan`).
3. **Mapping**: in progress. `slam_toolbox` on the Jetson, RViz on the workstation (see `ros2/SLAM.md`).
4. **Navigation**: planned. Nav2 localising on the saved map and driving to named places.

ROS networking uses default DDS discovery with a shared `ROS_DOMAIN_ID`. A Fast DDS discovery server
is planned, so rover1 can later talk to other robots (such as Piper) without relying on multicast.

### Web page

A page served from the Jetson to drive the rover and see what it sees, from a phone or a PC on the same
network.

![web page](docs/web_page.png)

Start the rover first, then the page, in a second terminal:
```bash
ros2 launch rover1_bringup rover1.launch.py
ros2 launch rover1_web web.launch.py
```
Then open `http://<jetson address>:8080`.

- **Camera**: live MJPEG stream (640x480, 15 fps) from the IMX219 through `nvarguscamerasrc`, using the
  full field of view and flipped because the camera is mounted upside down. The camera only runs while
  someone is watching, and stops 5 s after the last viewer leaves.
- **Driving**: a drag joystick (up = forward), WASD or arrow keys, Shift for full speed, and a speed
  slider. Full stick is 0.30 m/s and 2.0 rad/s (`max_linear:=` and `max_angular:=` change it).
- **Camera tilt**: ▲ / ▼ in 5 deg steps, a slider, and a level button. R / F / L on the keyboard. A
  marker on the video shows the angle.
- **Battery**: voltage, volts per cell, a rough percentage, and a warning colour when it is low.
- **STOP** button, and Space on the keyboard.
- **Status chips** show the connection, camera frame rate, and whether the ROS driver is listening.

Safety:
- **Deadman stop.** The page sends a drive command 10 times a second while a control is held. If none
  arrives for 0.4 s (tab closed, wifi dropped, phone locked), the node publishes a stop. Switching tabs
  or windows also stops. The diff_drive `cmd_vel_timeout` (0.5 s) and the ESP32 watchdog (0.3 s) are
  the next layers.
- When the page is idle it publishes nothing, so the gamepad keeps working alongside it.
- **No password.** Anyone on your network who opens the page can drive the rover. Only run it on a
  network you trust, and don't forward port 8080 from your router.

Options: `port:=`, `width:=` / `height:=`, `fps:=`, and `camera:=test` (a test pattern, no camera
needed). Troubleshooting is in `ros2/WEB.md`.

---

## Earlier design (archived)

The pre-ROS code (Arduino sketches, Python serial broker, Flask camera stream, voice commands) is on
the `archive/pre-ros` branch. The board's TCA9548A multiplexer, VL53L1X distance sensors and BNO085 IMU
were used by that design. The IMU may come back later to improve odometry for navigation.

---

## Change history

| Version | Date | Change |
| :--- | :--- | :--- |
| 3.1.0 | 2026-12-05 | New one-piece base plate and battery holder with caster tower (`hardware/cad/base/`), build photos in `docs/build/base/` (now `docs/build/prototype/base/`). |
| 3.0.0 | 2026-12-04 | All hardware built and working. Status of every part updated (wide-angle IMX219, tilt -30..+40, lidar deck, battery monitor, 3S LiPo). ROS 2 packages, web page section, flashing through the Jetson, llc 0.3.2. Mapping in progress with an RViz workstation. |
| 2.3.0 | 2026-11-26 | Camera tilt servo: llc v0.2.0 `C`/`U` commands, tilt mount CAD. |
| 2.2.0 | 2026-11-25 | Low-level controller firmware v0.1.0 described (in progress). |
| 2.1.0 | 2026-11-24 | Chassis section: credit to Weddell 2 (pokpong) and the jbowling remix, layer layout from `hardware/cad/rover1.3mf`, lidar deck noted as planned. |
| 2.0.0 | 2026-11-24 | Rewritten for the current goals (ROS differential drive, lidar navigation, camera web page). Speech and voice commands removed. Confirmed wiring, motor measurements and the new PlatformIO firmware added; the earlier design is marked for archiving. |
| 1.x | 2026-04 | Original README (Vosk/Piper voice, Flask stream, safety loop). |
