# Chassis build

Build photos for the current chassis (`hardware/cad/chassis/`, see its README for parts and hardware).
`chassis_target.png` is the reference render of the finished colour scheme, not a photo.

## Step 1: base, motors, battery holder, caster and bumper (2026-12-13)

Photos marked "upside down" show the rover resting on its spacer rods with the underside facing the camera.

| Photo | Shows |
| :--- | :--- |
| `01_underside_motors_holder_caster.jpg` | Underside of `base_plate_v17`, front to the left. Both JGB37 motors on their brackets, each standing on a `motor_spacer_25mm_v2` block (left motor on port E3, right on E2). `battery_holder_v9` runs down the middle with the battery tunnel, vent slots and the caster tower at the back end; the 3/4 in ball caster is screwed to the tower disc. Encoder cables come up through the corner openings. |
| `02_front_bumper_upside_down.jpg` | Front view, upside down, resting on the 8 mm spacer rods. `front_bumper_v7` (ROVER plate) is held by four M3x20 socket caps, flush in their counterbores. Below it is the level 1 frame (blue) with the camera openings. |
| `03_rear_switch_fuse_caster.jpg` | Rear view, right way up. Power switch and fuse holder fitted in the back of the level 1 frame, the four 8 mm spacer rods and the M3 side rods standing up from the base, and the caster tower under the back of the plate. |
| `04_battery_zeee_5200_3s.jpg` | The battery: Zeee 3S LiPo, 5200 mAh, 11.1 V, 50C. It slides into the battery holder tunnel. |
| `05_battery_holder_top.jpg` | `battery_holder_v9` seen from below the rover (upside down), caster disc at the top, front at the bottom. The two pairs of round holes give screwdriver access to the screws that hold the holder to the base plate; the long slots are vents. |
| `06_battery_holder_screw_recess.jpg` | Close-up through one of those access holes: the holder screw sits at the bottom of the recess, so a long screwdriver is needed. |
| `07_caster_screws.jpg` | The 3/4 in ball caster held to the caster tower disc with three small screws. |
| `08_motor_bracket_spacer_side.jpg` | Side view, right way up. The JGB37 motor bracket screwed to the 25 mm motor spacer block under the base plate, brass wheel hub on the motor shaft. Bumper on the left, caster on the right. |
| `09_rod_and_base_corner.jpg` | Back corner, right way up. One 8 mm spacer rod standing above the level 1 frame; the socket-cap screw under the base plate edge holds the rod's tapped end to the plate. |
| `10_battery_leads_bumper_off.jpg` | Front of the battery tunnel with the bumper removed (upside down). The battery's main lead and balance plug come out here; the four brass heat-set inserts take the bumper's M3x20 screws. |
| `11_bumper_top_view.jpg` | Bumper fitted, seen from above the upside-down rover: it wraps the front of the battery holder and closes the tunnel. |

## Step 2: power wiring (in progress)

| Photo | Shows |
| :--- | :--- |
| `12_power_wiring_inside_base.jpg` | Looking down into level 1, back wall on the right. The ZK-SJVA-4X buck-boost converter is screwed to its bosses on the base plate, with the barrel-plug lead for the Jetson coming off it. The fuse holder and power switch sit in the back wall of the level 1 frame (battery + -> fuse -> switch -> ESP32 board and buck). The brass heat-set inserts in the middle are for the Maker-ESP32-Pro, not fitted yet; a motor encoder cable is waiting for it. |

More photos to come once the ESP32 board is wired.
