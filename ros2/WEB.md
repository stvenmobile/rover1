# rover1 web page: camera, driving and tilt from a browser

2026-12-04. Working on the rover: camera at 15 fps, driving, tilt and battery.

## What's new

| Piece | Change |
| :--- | :--- |
| `rover1_hardware` | Subscribes to **/camera_tilt** (`std_msgs/Float32`, degrees, 0 = level, + = up) and sends `C <deg>` to the ESP32. The ESP32's reply goes out on **/camera_tilt/state** (latched). It also has the earlier auto `T 20` fix and /battery_state. |
| `rover1_web` (new) | A small Python node on port 8080. It serves the page, streams the camera as MJPEG, and publishes /cmd_vel and /camera_tilt. It only uses the standard library, so there's nothing to pip install. |
| firmware llc 0.3.2 | Tilt limits are -30..+40. `BATT_SENSE_FITTED = true`. |

![web page](../docs/web_page.png)

The page has a live camera view with a tilt marker, a drag joystick (up = forward), a speed slider, tilt
▲/▼/level plus a slider, a STOP button and a battery card. Keys: WASD or arrows to drive, Shift for full
speed, R/F to tilt, L to level, Space to stop. It works on a phone too.

### Safety

* The page sends a drive command 10 times a second while you hold the joystick or a key. The node stops
  the rover if no command arrives for 0.4 s, which covers a closed tab, dropped wifi or a locked phone.
  diff_drive's `cmd_vel_timeout` (0.5 s) and the ESP32 watchdog (0.3 s) back that up.
* Switching tabs or leaving the browser window also sends a stop.
* While the page is idle it publishes nothing, so the F710 still works. If both are used at once, the
  last command wins.
* There's no password. Anyone on your home network who opens the page can drive the rover.

### Camera

The node runs this pipeline only while someone is watching, and stops it 5 s after the last viewer leaves:

```
nvarguscamerasrc wbmode=1 ! 1640x1232@30 (full field of view) ! nvvidconv flip-method=2 ! 640x480
  ! videorate 15 fps ! jpegenc ! multipartmux -> the node -> browser
```

It skips the first 10 frames (dark or off colour). Only one program can use the camera at a time, so
close any other camera program while the page is open.

## Install on the Jetson

The packages live in the repo, so on the Jetson (`~/rover1` is the checkout, `~/rover1/ros2` the workspace):
```bash
cd ~/rover1 && git pull
cd ros2 && colcon build --packages-select rover1_hardware rover1_web && source install/setup.bash
gst-inspect-1.0 jpegenc multipartmux | grep -E "^Factory|No such"   # both come with JetPack
```
If one GStreamer element is missing: `sudo apt install gstreamer1.0-plugins-good`.
New firmware is flashed from the Jetson with `tools/flash_llc.sh` (see the comments at its top).

## Run

One command starts the rover and the page, and prints the page's address (looked up at start, so it
stays right if the Jetson's IP changes):
```bash
bash ~/rover1/tools/start_rover1.sh                  # add teleop:=joy for the F710 as well
```
Ctrl+C stops both. To start it from another startup script, add that line to it.

Or by hand, terminal 1:
```bash
ros2 launch rover1_bringup rover1.launch.py          # add teleop:=joy for the F710 as well
```
Terminal 2:
```bash
ros2 launch rover1_web web.launch.py
```
Then open the address the web node prints (`http://<jetson-ip>:8080/` or `http://<hostname>.local:8080/`) on a phone or PC.

With the wheels off the ground first, check that:
1. The header chips show `connected`, `camera … fps` and `driver ready`. The battery card shows a voltage.
2. Pushing the joystick up turns both wheels forward. Letting go stops them.
3. ▲ tilts the camera up and the tilt marker follows.
4. Closing the tab while driving stops the wheels within half a second.

Options: `port:=8000`, `max_linear:=0.2` (m/s at full stick, default 0.30), `max_angular:=1.5`
(rad/s, default 2.0), `width:=1280 height:=960` (more detail, more wifi), `fps:=10`,
`camera:=test` (test pattern, no camera needed).

Tilt without the page:
```bash
ros2 topic pub --once /camera_tilt std_msgs/msg/Float32 "{data: 20.0}"
ros2 topic echo /camera_tilt/state
```

## If something doesn't work

| Symptom | Likely cause |
| :--- | :--- |
| `driver not running` | The rover launch isn't running, or diff_drive failed to start. Check terminal 1. |
| `camera restarting`, gst errors in terminal 2 | Another program has the camera, or nvargus-daemon is stuck: `sudo systemctl restart nvargus-daemon`. |
| Picture is upside down | Change `flip-method=2` to `0` in `rover1_web/server.py`. |
| Battery card says "no sensor fitted" | The ESP32 isn't sending B lines. Flash llc 0.3.2 (`BATT_SENSE_FITTED = true`). |
| Tilt buttons do nothing | Is the driver from this bundle built? `ros2 topic info /camera_tilt` should show 1 subscriber. |
| Page doesn't load | Check the Jetson firewall (`sudo ufw status`) and that you used port 8080. |

To start the page automatically with the rover later, it could be added to `rover1.launch.py` as a
`web:=true` option.
