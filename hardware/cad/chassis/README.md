# rover1 chassis (sandwich frame), 2026-12-06

Three flat plates clamped by four 8 mm stainless spacer rods (M4 threaded through). Front and back walls carry
the rods in a boss at each bend. Decorative louvred side walls ride on four M3 threaded rods. Layout constants are
in `coords.py` (plate frame: X across 0..180, Y up, Z front 8 .. back 188; front = battery/bumper end).

## Print list

| Part | File | Qty | Notes |
| :--- | :--- | :--- | :--- |
| Base plate v17 | `deck_base_plate_v17.stl` | 1 | 180 wide; flat, no raised tabs; 8.4 x 1 mm rod pockets on top, 4.5 holes for M4x16 from below; M3 side rods go THROUGH (3.4) with a flush hex pocket on top for the upper nut (v16 had blind insert holes: drill those through to 3.4); zip-tie pairs only between the bracket outlines (Z 88, 111); buck converter 14 mm closer to the centre (holes X 108.6..150). Board bosses: 4.3 holes for M4 heat-set inserts (5.0 OD), melted in. Bosses up. |
| Jetson deck v10 | `deck_jetson_plate_v10.stl` | 1 | 180 wide; deck v9 (deck v8 with M2.5 inserts, flattened: tabs and edge walls removed, 8.4 rod through holes, 3.4 M3 holes) changed by `deck_plate.py` (Steve, 2026-12-13). Bosses up. |
| Lidar plate v6 | `deck_lidar_plate_v6.stl` | 1 | v6 (Steve, 2026-12-14, `deck_lidar_plate.py` from v4): 12 x 3.4 mm through holes for M2.5 heat-set inserts in the 7 mm plate, no bosses (both faces flat): 4 at the RPLidar A1 holes (62/118, 63 and 70/110, 133; inserts from the top, lidar on 25 mm standoffs on top), 4 for the lidar's USB controller board under the plate between the lidar's back pair of holes (18.5 x 14 mm rectangle centred at X 90, Z 133, 18.5 across; inserts from below), and 4 for the lidar shield's screws at (48/132, 88) and (59/121, 140) (inserts from the top). The lidar cable goes down through the centre slot. Rod pockets, M3 holes, vents and the antenna slot as v4: blind 8.4 x 3 mm rod pockets underneath, 3.4 M3 holes. Print top face down, no supports. v5 had the board behind the lidar with its own cable slot. Render `renders/lidar_v6_shield_layout.png`. |
| Lidar shield | `lidar_shield_v3.stl` | 1 | v3 (Steve, 2026-12-14, `lidar_shield.py`): nose (motor end) 2 mm longer than v2 so the shield can slide back to line up with the plate inserts. v2: cosmetic 2 mm wall round the A1's standoffs and triangular plate, 1.5 mm clear of the plate outline (taken from the Slamtec A1M8 drawing: head d70, motor end d40 42 mm from the head centre, standoff corners), 31 mm tall = 25 mm standoffs + 6 mm A1 plate, so it ends at the top of the A1 plate, under the drive belt and far below the laser. Held by 4 x M2.5x6 screws through 3 mm lugs at its base into heat-set inserts in the lidar plate (inserts from the top), so it comes off without touching the lidar. The cable slot is inside it. Print standing on its base, no supports. Render `renders/lidar_shield_v3_iso.png`. |
| Level-1 frame | `frame_level1_v7.stl` | 1 | v7 (Steve, 2026-12-10): rod holes opened up so the frame slides on easily: 8 mm rods 8.4 -> 8.8, M3 side rods 3.4 -> 3.6, each with a 0.6 mm 45 deg lead-in chamfer top and bottom (`frame_holes.py`, from v6). Otherwise same as v6: One ring per level (Steve, 2026-12-08): camera wall (front) + fuse/switch wall (back) + 4 mm bottom rails along both sides + two full-height rod pads per side (M3 side rods through them). Front/back walls keep the 8.4 rod bosses and fillets. v2: corner walls close the slots between the front/back walls and the side panels, standing 1 mm proud of the panels (paint line), with a half-lap lip behind each panel end. v3: the corners are solid (no air space inside the curve). v5 (Steve): a 4 mm top rail matches the bottom rail on both sides (blue edge top and bottom of the vents, stiffer ring). v6 (Steve): the corners run straight into the rod pads (no gap) and the inside is smooth, following the wall's inner line down to the pad face. Prints standing; the top rails need (tree) supports (181.4 x 180 x 47.3). |
| Level-2 frame | `frame_level2_v8.stl` | 1 | v8 (2026-12-10): same looser rod holes as level-1 v7 (`frame_holes.py`, from v7). Otherwise same as v7: Same ring with the eyes wall (front) and the plain wall (back). v7 (Steve): eyes v2 - 25.5 mm holes 48 mm apart, housings for the wider diffuser cup, M2 pilots at 16.4 mm. |
| Side panel | `side_panel_v3.stl` | 4 (3 with the charge panel) | Removable, 2.5 mm, louvred (v3: screws at the 4 corners, bigger vent), half-lap rabbet on the inner face at both ends, outer face flush with the plate edge. 4 x M3x14 flat-head each (countersunk) into hex nut pockets on the pads' inner faces. Print lying on its outer face. Same part on all four sides. |
| Side panel, charge port | `side_panel_charge_v2.stl` | 1 | 2026-12-13 (Steve, `side_panel_charge.py`): side_panel_v3 with an 11.8 mm hole for a panel-mount 5.5 x 2.1 barrel jack (charge input, wired to the battery side of the fuse/switch; charge in place with the rover switched off). Hole at mid-height, centred between the shortened vent and the end screws (23 mm to each). 1.5 mm rounded boss on the inner face round the jack (4.0 mm total there); it clears the level-1 frame's rails and pads, and the jack nut stops about 1 mm short of the rod pad. Replaces one side_panel_v3 on level 1, either side: flip it upside down to put the jack at the other end. Print lying on its outer face, boss up. |
| Eye diffuser | `eye_diffuser_v2.stl` | 2 | v2 (Steve): cup with a flat 23.6 mm face (1 mm), the 23 mm Jewel sits inside it. Goes in from inside the frame; its 28 mm flange bears on the wall. White or natural PETG, face down. |
| Eye cap | `eye_cap_v2.stl` | 2 | v2: two rims, the outer holds the diffuser flange, the inner clamps the Jewel's edge inside the cup; 18 mm centre opening leaves the solder pads reachable. 2 x M2x6 self-tap each. |
| Battery holder v9 | `battery_holder_v9.stl` | 1 | Front flush with the plate edge, caster tower +25 mm. Top and bottom tab on each side of the mouth (4 x M3 heat-set inserts, 3.7 hole) with a 14 mm gap between them for the battery leads, and a 4 mm fillet where each tab meets the tunnel wall. |
| Front bumper v9 | `front_bumper_v9.stl` + `front_bumper_v9_text.stl` | 1 | v9 (Steve, 2026-12-14): 22 x 12 mm finger slot in the middle of the top deck, open at the back edge, so the balance-lead plug parked behind the bumper can be pulled up for charging without taking the bumper off. v8: 3 mm top deck closes the gap (seen from above) between the bumper and the base plate's front edge; it tucks 2 mm under the plate edge and stops 0.4 mm short of the holder's mouth and ears, so the bumper still slides straight off forwards. v7: counterbores 3.0 mm deep so M3 socket-cap heads sit flush; screws are 4 x M3x20 into the holder's ear inserts (bottom pair through the gate bar, top pair through D-shaped bosses). v6: ROVER 8 mm tall inside a raised 48 x 17 mm licence-plate border; v4: bottom edge 45.5 below the plate and a 3.5 mm raised stripe along the bottom (both in the text STL). Body and text are separate STLs in the same position: load both as one object with two parts and give the text its own filament (dark grey bumper, red letters). `front_bumper_v9_one_colour.stl` = both merged. (`front_bumper_v7_ams.stl` / `.3mf` are the old v7 two-colour set-up.) Print top edge down, no supports. Build needs manifold3d 3.2.1. |
| Bumper slot cap v1 | `front_bumper_cap_v1.stl` | 1 | Snaps into the bumper's finger slot (top flush with the deck) and hides the balance plug; pull it out to charge. Two 1 mm spring legs hook 0.5 mm under the deck; small pry notch at the back edge. Dark grey like the bumper. Print top face down, no supports (`front_bumper.py` makes it too). |
| Motor spacer v2 | `motor_spacer_25mm_v2.stl` | 4 | 40 x 40 x 25, M3x40 bracket screws. Extra 3.4 hole + hex nut pocket (top face, against the plate) for the lower nut of the M3 side rod: fit with the pocket on the OUTBOARD side. Bracket screws: M3x40 countersunk, head from the TOP of the base, nut under the bracket foot (see Hardware). |

## Hardware

- Motor brackets (2026-12-10, Steve): 16 x M3x40 countersunk (ISO 10642 / DIN 7991) from the TOP of the base, down through plate (7) + spacer (25) + bracket foot, nut (or nyloc) underneath. The 8 OUTER holes (X 10 and X 170, Z 50/80/115/145) MUST be countersunk 90 deg to about 6.8 mm at the surface (about 1.7 mm deep) so the heads sit at or just below the top face: the level-1 frame's bottom rails and rod pads sit right on top of them (rail X 2.8..10.8 along Z 46..150, pads to X 12.8), so nuts on top there stop the frame sitting flat. The 8 inner holes (X 34/146) are 14 mm or more from the frame and could keep a nut on top, but countersinking all 16 keeps it uniform. Fit check 2026-12-10: nothing else on the base top (holder nuts, caster screws, board bosses, zip ties, side-rod nuts) touches the level-1 frame, and nothing on the deck or under the lidar plate touches the level-2 frame.
- 4 x 8 mm solid rod (cut from plotter rail), one tapped M4 end each, 101.6 to 105.6 mm long (about 103.5 is ideal); tapped end DOWN with M4x16 from under the base, plain end up into the lidar plate's 3 mm pocket. Locating and stiffening only: the 4 M3 side rods (nylocs on top of the lidar plate) clamp everything.
- 4 x M3 threaded rod about 125 mm: lower nut in the spacer's pocket, upper nut in the base's top pocket (locks the rod to the base), nyloc + washer on top of the lidar plate. Side rods at X 7 / 173, Z 65 / 131. Wheels stay where they were (221 mm separation).
- Walls are 0.2 mm shorter than the 47.5 gap, so the rods take the clamp load and the deck can't rattle.

## Assembly order

Base plate -> rods into the base pockets (M4x16 from below, snug) -> level-1 frame dropped over the rods and M3 rods
-> deck -> level-2 frame -> lidar plate (rod ends into its pockets); side panels screw on last and come off for access
-> M3 nylocs on top (each M3 rod is first locked to the base with a nut on each side).

## Eyes wiring

Chain them: ESP32 data -> eye 1 DIN, eye 1 DOUT -> eye 2 DIN; both on 5 V and GND. Writing the same colours to pixels 0-6 and 7-13 keeps the patterns in sync. A free servo header (JP16 GPIO26 or JP19 GPIO25) gives 5 V, GND and data on one plug. 14 LEDs at full white draw about 0.85 A.

## Scripts

`coords.py` (layout constants, imported by the others), `base_plate.py` (needs `base_outline.json`, `wall_template.stl`),
`flat_plates.py` (deck v9 / lidar v4 from deck v8 / lidar v2 STLs), `deck_plate.py` (deck v10 from deck v9), `deck_lidar_plate.py` (lidar v6 from v4), `lidar_shield.py` (lidar shield), `walls.py` (needs `wall_template.stl` and the
camera mask `mask_RaspberryPiCameraV2_tilt.stl`), `battery_holder.py`, `front_bumper.py` (needs `battery_holder.py`, `bumper_text.py`), `motor_spacer.py`, `eyes.py` and `lower_back_wall.py` (need `wall_installed.stl` from walls.py), `frame_holes.py` (looser rod holes: level-1 v6 -> v7, level-2 v7 -> v8), `frames.py` (joins the walls into the level frames and makes the side panels; run walls.py, eyes.py, lower_back_wall.py first). `side_panel_charge.py` (charge-port side panel, uses `frames.py`).
Fit check 2026-12-06: no overlaps between plates, walls, side walls and rods.

## Rebuilding

The committed STLs are the ones to print; you only need the scripts to change a part. Some scripts start from an
older STL that is no longer in the repo (removed in commit d809604 to keep only current parts). Restore the one you
need from git history next to the script, for example:

    git show d809604^:hardware/cad/deck/deck_jetson_v8_m25.stl > deck_jetson_v8_m25.stl

| Script | Needs (removed in d809604) | Path in d809604^ |
| :--- | :--- | :--- |
| `flat_plates.py` | `deck_jetson_v8_m25.stl`, `lidar_plate_v2.stl` | `hardware/cad/deck/` |
| `deck_plate.py` | `deck_jetson_v9.stl` | `hardware/cad/chassis/` |
| `frame_holes.py` | `frame_level1_v6.stl`, `frame_level2_v7.stl` | `hardware/cad/chassis/` for level 1 (level 2 v7 was never committed). Both are also what `frames.py` writes, so you can rebuild them instead. |
| `deck_lidar_plate.py` | `deck_lidar_plate_v4.stl` (removed later, in the lidar v5 PR: `git show 5165fd3:hardware/cad/chassis/deck_lidar_plate_v4.stl`) | `hardware/cad/chassis/` in 5165fd3 |
| `walls.py` | `mask_RaspberryPiCameraV2_tilt.stl` | `hardware/cad/deck/` |

`deck_jetson_v8_m25.stl` and `lidar_plate_v2.stl` can also be rebuilt from scratch with `jetson_deck.py` and
`lidar_plate.py` in `hardware/cad/legacy/` (see its README).
