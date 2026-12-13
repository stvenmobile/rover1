# Chassis build

Build photos for the current chassis (`hardware/cad/chassis/`, see its README for parts and hardware).
`chassis_target.png` is the reference render of the finished colour scheme, not a photo.

## Step 1: base, motors, battery holder, caster and bumper (2026-12-13)

The base plate is shown **upside down** in photos 1 and 2 (underside facing the camera).

| Photo | Shows |
| :--- | :--- |
| `01_underside_motors_holder_caster.jpg` | Underside of `base_plate_v17`, front to the left. Both JGB37 motors on their brackets, each standing on a `motor_spacer_25mm_v2` block (left motor on port E3, right on E2). `battery_holder_v9` runs down the middle with the battery tunnel, vent slots and the caster tower at the back end; the 3/4 in ball caster is screwed to the tower disc. Encoder cables come up through the corner openings. |
| `02_front_bumper_upside_down.jpg` | Front view, upside down, resting on the 8 mm spacer rods. `front_bumper_v7` (ROVER plate) is held by four M3x20 socket caps, flush in their counterbores. Below it is the level 1 frame (blue) with the camera openings. |
| `03_rear_switch_fuse_caster.jpg` | Rear view, right way up. Power switch and fuse holder fitted in the back of the level 1 frame, the four 8 mm spacer rods and the M3 side rods standing up from the base, and the caster tower under the back of the plate. |

Next step: power wiring to the Maker-ESP32-Pro and the buck converter.
