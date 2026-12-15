# Chassis build

Build photos for the current chassis (`hardware/cad/chassis/`, see its README for parts and hardware).
`chassis_target.png` is the reference render of the finished colour scheme, not a photo.

Photos marked "upside down" show the rover resting on its spacer rods with the underside facing the camera.

## Step 1: base, motors, battery holder, caster and bumper (2026-12-13)

| Photo | Shows |
| :--- | :--- |
| `01_underside_motors_holder_caster.jpg` | Underside of `base_plate_v17` (upside down), front to the left. Both JGB37 motors on their brackets, each standing on a `motor_spacer_25mm_v2` block (left motor on port E3, right on E2). `battery_holder_v9` runs down the middle with the battery tunnel, vent slots and the caster tower at the back end; the 3/4 in ball caster is screwed to the tower disc. Encoder cables come up through the corner openings. |
| `02_front_bumper_upside_down.jpg` | Front view, upside down. `front_bumper_v7` (ROVER plate) is held by four M3x20 socket caps, flush in their counterbores. Below it is the level 1 frame (blue) with the camera openings. |
| `03_rear_switch_fuse_caster.jpg` | Rear view, right way up. Power switch and fuse holder in the back of the level 1 frame, the four 8 mm spacer rods and the M3 side rods standing up from the base, and the caster tower under the back of the plate. |
| `04_battery_zeee_5200_3s.jpg` | The battery: Zeee 3S LiPo, 5200 mAh, 11.1 V, 50C. It slides into the battery holder tunnel from the front. |
| `05_battery_holder_top.jpg` | `battery_holder_v9` from below the rover (upside down), caster disc at the top, front at the bottom. The long slots are vents; the round holes give screwdriver access to the screws inside the tunnel. |
| `06_battery_holder_screws_tunnel.jpg` | Looking into the front of the empty tunnel (bumper off, upside down). The holder is screwed to the base plate through the tunnel floor with countersunk screws, so the battery slides over flat heads. The brass inserts round the opening take the bumper screws. |
| `07_battery_holder_screws_closeup.jpg` | Close-up of the two countersunk holder screws at the front of the tunnel, sitting flush with the floor. |
| `08_caster_screws.jpg` | The 3/4 in ball caster held to the caster tower disc with three small screws. |
| `09_motor_bracket_side.jpg` | Side view, right way up. The JGB37 motor in its bracket, the bracket on the 25 mm motor spacer block under the base plate, brass wheel hub on the shaft. **Use threadlocker on the four bolts that hold each motor to its bracket** (visible round the hub); vibration loosens them. Bumper on the left, caster on the right. |
| `10_motor_bracket_nuts_on_spacer.jpg` | Close-up of the bracket foot on the spacer block (upside down): the long M3 screws come through base plate and spacer, nuts on the bracket. |
| `11_rod_and_base_corner.jpg` | Back corner, right way up. An 8 mm spacer rod above the level 1 frame, with the socket-cap screw visible under the base plate edge. |
| `12_rod_cap_screw_under_base.jpg` | Close-up from below (upside down): the M4 socket-cap screw through the base plate corner into the tapped bottom end of the 8 mm rod. |
| `13_battery_leads_bumper_off.jpg` | Front of the tunnel with the battery in and the bumper removed (upside down). The main lead and the balance plug come out here; the four brass heat-set inserts take the bumper's M3x20 screws. |
| `14_bumper_top_view.jpg` | Bumper fitted, seen from above the upside-down rover: it wraps the front of the battery holder and closes the tunnel. |

## Step 2: power wiring (in progress)

| Photo | Shows |
| :--- | :--- |
| `15_power_wiring_inside_base.jpg` | Looking down into level 1, back wall on the right. The ZK-SJVA-4X buck-boost converter is screwed to its bosses on the base plate, with the barrel-plug lead for the Jetson coming off it. The fuse holder and power switch sit in the back wall of the level 1 frame (battery + -> fuse -> switch -> ESP32 board and buck). The brass heat-set inserts in the middle are for the Maker-ESP32-Pro, not fitted yet; a motor encoder cable is waiting for it. |

| `16_level1_wiring_closeup.jpg` | Back half of level 1 with the wiring in progress. Battery lead with its connector at the back, the wiring at the fuse holder and switch on the back wall, the ESP32 board's heat-set inserts still empty, and an encoder cable laid across the plate. |
| `17_level1_wiring_overview.jpg` | All of level 1 from above, back wall on the left. Buck-boost converter at the bottom showing 19.05 V out, Jetson barrel-plug lead next to it, encoder cables routed round the edge, ESP32 board inserts in the middle. |

### Power wiring notes

- **Common ground:** all grounds (battery minus, buck converter in and out, ESP32 board) are tied to one ground screw on the base plate near the buck converter.
- **Charging jack:** the panel-mount barrel jack is wired straight to battery plus and minus, so the battery can be charged in place with the power switch OFF. The robot cannot be powered on while it is charging.
- Battery plus -> fuse -> switch -> splits to the ESP32 board and the buck converter; the buck feeds the Jetson (19 V).

More photos to come once the ESP32 board is wired.

## Step 3: Jetson plate, lidar plate and camera tilt (2026-12-14)

These sub-assemblies are built on the bench before they go on the rods.

| Photo | Shows |
| :--- | :--- |
| `18_jetson_plate.jpg` | `deck_jetson_plate_v10` with the Jetson Orin Nano dev kit screwed down in the centre (M2.5 into heat-set inserts). The two Wi-Fi antenna connectors are mounted through the plate beside it; the antennas stick up through the slot in the lidar plate above. |
| `19_lidar_plate_top.jpg` | `deck_lidar_plate_v6` from the top with the RPLidar A1 on its 25 mm standoffs (M2.5 into heat-set inserts in the plate). Shield not fitted yet. |
| `20_lidar_plate_underside_usb_board.jpg` | Underside of the lidar plate: the lidar's USB controller board is screwed under the plate, and the lidar cable comes down to it through the centre slot. |
| `21_lidar_shield_fitted.jpg` | `lidar_shield_v3` fitted round the lidar's standoffs and base, held by four M2.5x6 screws into inserts in the plate. It comes off without touching the lidar. |
| `22_camera_tilt_front.jpg` | Camera tilt assembly (`hardware/cad/tilt/`, v6) from the front: the wide-angle IMX219 camera board in `tilt_cradle_v6`, the DS-929MG servo on the left side of `tilt_frame_v6`, the 608ZZ pivot bearing in the right cheek, ribbon cable out the back. |
| `23_camera_tilt_rear.jpg` | The same assembly from behind: ribbon cable to the Jetson, servo lead (goes to servo jack 33 on the ESP32 board). |
| `24_camera_tilt_mounted_front.jpg` | The tilt assembly mounted on the camera opening in the front wall of the level 1 frame, above the bumper. Servo on the left, pivot bearing on the right. |
| `25_camera_tilt_mounted_side.jpg` | The mounted tilt assembly from the side: the frame bracket sits on the wall and the servo lead goes into level 1. |
| `26_bumper_v9_balance_plug_slot.jpg` | The updated bumper, `front_bumper_v9` (`hardware/cad/chassis/`). The new top deck closes the gap between bumper and frame, and its finger slot leaves the battery's balance plug reachable for charging without taking the bumper off. |
| `27_camera_tilt_cover_fitted.jpg` | The updated camera tilt cover (`hardware/cad/tilt/tilt_cover_v8.stl`) fitted over the tilt assembly on the front of the level 1 frame, screwed on at the corners, with the camera looking out through its window. |

## Step 4: IMU (2026-12-15)

| Photo | Shows |
| :--- | :--- |
| `28_imu_standoff.jpg` | Top of the base plate behind the front wall of level 1. A brass M3 standoff is screwed onto the end of one of the front battery-holder mounting screws where it comes through the plate, so the IMU needs no extra hole. |
| `29_imu_mounted.jpg` | The GY-BNO08X (BNO085) IMU board held on that standoff with a single M3 screw, which is enough to keep it steady. **Mount it with the board's X axis facing forward** (toward the bumper). Its header wires go to the ESP32 board. |

