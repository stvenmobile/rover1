# Jetson deck (lidar base, one piece)

**v4 (2026-11-28, current): `deck_jetson_v4.stl`.** v3 with all four pads full 7.2 mm round cylinders.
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
`python3 jetson_deck.py . ../base_RplidarA1_A.STL ../base_RplidarA1_B.STL jetson_parts.stl`
(needs numpy, trimesh, manifold3d, shapely, cadquery-ocp).

## Lidar shelf (for later)

`lidar_plate_merged.stl` = the same two halves merged into one 180 x 196 x 7 mm part, with the RPLidar A1's
four holes and all original openings kept; only the joint line and the tab screw holes are filled.
Built by `lidar_plate.py` (imports helpers from `jetson_deck.py`). The Jetson deck has no lidar holes.
