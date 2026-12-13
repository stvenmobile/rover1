> **Legacy (2026-12-13).** This folder was `hardware/cad/deck/`. It holds the earlier deck/lidar designs and their
> generator scripts, kept because the current chassis plates (`hardware/cad/chassis/`) were derived from them.
> The STLs named below were removed in commit d809604 (restore with `git show d809604^:hardware/cad/deck/<file>`).
> Renamed here: `base_RplidarA1_A.STL` / `base_RplidarA1_B.STL` -> `rplidar_a1_base_a.stl` / `rplidar_a1_base_b.stl`
> (the two Weddell 2 `base_RplidarA1` half-plates), `lens_holder.STL` -> `lens_holder.stl`,
> `lidar_serial_housing.STL` -> `lidar_serial_housing.stl`.

# Jetson deck (lidar base, one piece)

**v8 (2026-12-05, current, the one to print): `deck_jetson_v8_m25.stl`.** Renders: `render_v7_top.png`,
`render_v8_boss.png`. v7 with blind holes for M2.5 heat-set inserts in the four Jetson bosses: 3.2 mm,
6.5 mm deep from the boss top (5.9 mm of solid below). The Jetson uses M2.5 hardware (its carrier holes are
~2.7 mm). An M3 variant (3.7 mm hole, `INSERT=m3`) can be built but is unused and not committed.
Build: `python3 jetson_deck.py . rplidar_a1_base_a.stl rplidar_a1_base_b.stl jetson_parts.stl`.
v5-v7 below were intermediate steps and their STLs are not committed.

**v7: `deck_jetson_v7.stl`.** v6 without the M2.5 nut traps; the 2.8 mm Jetson
mounting holes now run through the full 12.4 mm (plate + boss). The two raised square pads near the joint
(left over from the screws that joined the original half-plates) are shaved flush.

**v6: `deck_jetson_v6.stl`.** v5 with the gaps between the walls and all eight
corner bosses filled (convex hull of each boss and the end of its wall, boss holes re-drilled 3.1 mm). The
fill overhangs the plate edge slightly beside the front/back bosses, at the bosses' own level (Y 7-12).

**v5: `deck_jetson_v5.stl`.** Per Steve:
- No pockets: the deck top under the board is flat, full 7 mm plate. The board stands on four round bosses
  7.2 mm across and 5.4 mm tall (PCB underside 12.4 mm above the plate bottom), so its lowest part
  clears the floor by 0.6 mm. Screws: M2.5 x 16 with nuts in the traps underneath.
- Board moved 15 mm toward the jack side (centre X=105; holes at X 69.5/127.5, Z 52/138). The cross-braced
  opening moves with it; the jack-side cable slot is narrowed to X 150-166 to stay clear.
- Low walls along both sides (Z 40-156) and along front and back between those bosses only (X 46-134):
  same section as the boss gussets, 5 mm tall (top level with the bosses at 12 mm), 3 mm flat top, 45 degree
  slope inboard. They cover the two thin slots along the front and back edges.
- Wall top (12.0) is below the PCB underside (12.4), so plugs in the jacks pass over the jack-side wall.
- Clash check: no contact except the stock flat Wi-Fi antennas/leads at two bosses (remove them, as in v4).

**v4: `deck_jetson_v4.stl`.** v3 with all four pads full 7.2 mm round cylinders.
Two v3 pads were cut in half by the dev kit's two stock flat Wi-Fi antennas (48 x 11 mm strips hanging
2-3 mm under the board's far edge) and their leads; those are replaced by the bulkhead antennas, so they are
no longer allowed for at the pads. The nearest part kept is 4.1 mm from a hole centre (pad radius 3.6).
Remove the stock antennas and keep their leads clear of the pads.

**v3: `deck_jetson_v3.stl`.** Same layout as v2, but every recess has a flat floor:
one 1.5 mm recess over the whole board area, then rectangular pockets at 3.6 and 5.4 mm (bounding boxes of
the underside parts, merged when closer than 4 mm). In practice the tall parts (M.2 cards, connectors) cover
most of the board, so the floor under the board, including the cross brace, is 1.6 mm. The four mounting
pads are flat, full height (7 mm) round each hole, notched only where a part sits over them; the pad at the
corner where the stock Wi-Fi antenna leads run is NOT notched for them, so route those leads to the
bulkheads, clear of that corner. Clash check: no contact apart from those leads.

**v2: `deck_jetson_v2.stl`.** Per Steve: the through-opening under the board now
stays 10 mm inside the mounting-hole rectangle (38 x 66 mm, X 64.5-102.5 / Z 62-128) with an 8 mm cross brace
across it. The rest of the plate under the board is solid 7 mm, recessed from the top only where a part on
the board's underside hangs down (floor at least 1.5 mm). The lidar holes and the tab screw holes are filled.
Clash check against the STEP model: no contact. Everything below describes v1 (`deck_jetson_v1.stl`, big
through-window and pads) except where v2 changes it; slots, antenna holes, nut traps are unchanged.

`deck_jetson_lidar.stl` = `base_RplidarA1_A` + `base_RplidarA1_B` merged (the halves overlap at their tabs;
the deck is 180 x 196 x 7 mm, corner posts to 12 mm), with an Orin Nano Developer Kit mounted flat on the
+Y face (the side the corner posts stick out of). Built by `jetson_deck.py`.

- Jetson: M2.5 holes on the P3768 carrier's 86 x 58 mm pattern, centred on the deck, I/O jacks toward the
  X=180 side (set `IO_SIDE = -1` for the other side). No standoffs: the PCB rests on four pads round its
  holes; everything on the board's underside (up to 4.9 mm) drops into a 92 x 104 mm through-window, and two
  pads have pockets where parts or the stock Wi-Fi antenna leads sit over them. Hex M2.5 nut traps underneath.
  Top of fan ~30 mm above the deck.
- Antennas: two 6.6 mm holes for (RP-)SMA bulkheads at X=24, Z=56/140 (side away from the jacks), with a
  12 mm counterbore from below leaving a 3 mm wall.
- Air and cables: the window under the board, plus 20 x 64 mm slots beside both long edges of the board.
  The four big lightening windows of the original halves are closed (they would have merged with the
  Jetson window and left the deck floppy). The lidar's four holes fall inside the window and are gone.
- Source: Jetson geometry from `hardware/vitamins/P3766-P3768SKU4-P3767ENVELOPE.stp`
  (`step_to_parts.py` makes `jetson_parts.stl` from it, used for the pockets and the clash check).

Regenerate: `python3 step_to_parts.py <stp> jetson_parts.stl` then
`python3 jetson_deck.py . rplidar_a1_base_a.stl rplidar_a1_base_b.stl jetson_parts.stl`
(needs numpy, trimesh, manifold3d, shapely, cadquery-ocp).

## Lidar shelf (for later)

Note: `deck_jetson_lidar.stl` is NOT the lidar plate; it is Jetson deck v1 (the old name).

**v2 (2026-12-06, current): `lidar_plate_v2.stl`** (render `render_lidar_plate_v2.png`), built by `lidar_plate.py`.
Per Steve: the four big lightening windows are filled; ventilation is a 20 x 64 mm slot near each side and a
16 x 30 mm slot in the centre, all at least 20 mm from the lidar holes. The four lidar holes (62|118, 63 and
70|110, 133) are plain 2.8 mm M2.5 through holes for bolts + washers from below into M2.5 standoffs; no nut
pockets. Joint slits and the raised joint screw pads are filled/shaved.

v1:

`lidar_plate_merged.stl` = the same two halves merged into one 180 x 196 x 7 mm part, with the RPLidar A1's
four holes and all original openings kept; only the joint line and the tab screw holes are filled.
Built by `lidar_plate.py` (imports helpers from `jetson_deck.py`). The Jetson deck has no lidar holes.
