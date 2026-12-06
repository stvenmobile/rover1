# Base plate and battery holder (bottom layer)

Replaces the two-piece Weddell 2 `motorPlate-dual` after the 2026-12-03 crash, when a USB cable caught in a
wheel and the layers above tore six of the eight tabs off the old base. Printed in white PETG.
Build photos: [`docs/build/base/`](../../../docs/build/base/).

| File | What it is |
| :--- | :--- |
| `base_plate_v15.stl` | The base plate, one piece, 180 x 196 mm (tabs to 196 x 12 mm). Print flat, tabs up. |
| `battery_holder_v5.stl` | Battery tunnel + caster tower, one piece, screwed flush under the plate. Print plate-face down, supports under the caster disc. |
| `battery_front_gate_v5.stl` | Bar across the tunnel's open end so the battery can't slide out. |
| `balance_clip_v1.stl` | Snap clip for the balance plug. **Not used**: the balance lead comes out the side and stays put without it. |
| `base_plate.py`, `battery_holder.py`, `balance_clip.py` | Scripts that make the STLs (all sizes are parameters at the top). |
| `base_Motor_A.STL` | Original Weddell 2 half plate: `base_plate.py` takes the plate outline and the post / wall tabs from it. |
| `drawing_top_v15.png` | Top view with hole positions. |

Regenerate (needs numpy, trimesh, manifold3d, shapely, networkx):

    python3 base_plate.py . base_Motor_A.STL ../deck/mask_template.STL
    python3 battery_holder.py .
    python3 balance_clip.py .

Frame: X across (0..180), Y up (plate 0..7, tabs to 12), Z front to back (plate 8..188, front = low Z, the end
with the power-lead openings). Same frame as `../deck/jetson_deck.py`.

## Base plate

- **Tabs.** 4 post tabs (corners) and 4 wall tabs (front and back, for the mask walls) at the original hole positions
  (posts (8.4, 32.1) (8.4, 163.9) (171.6, ...); walls (45.1, 3.5) (45.1, 192.5) (134.8, ...)). Above the plate top
  each tab keeps its original shape, because the masks wrap tightly round them. The strength comes from below:
  the part of each tab that sticks out past the plate edge is filled solid to the plate bottom (12 mm thick instead
  of a 5 mm shelf), with filleted roots.
- **JGB37 motor brackets.** 4 x M3 per bracket, 24 mm across x 30 mm front to back, copied from `motorPlate-dual`:
  X 10 / 34 and 146 / 170, Z 50 / 80 and 115 / 145. 3.4 mm through holes for screws and nuts. Holes at all four
  corners, so either end can carry the wheels.
- **Boards.** Maker-ESP32-Pro (48.5 x 72.7, centred at X 59, Z 98) and ZK-SJVA-4X buck-boost (41.4 x 59.4, outer
  holes 16 mm from the side edge), long edges front to back, side by side. 8 bosses (10 mm, 4 mm tall) with 4.3 mm
  blind holes, 6.5 mm deep, for M4 x 5 mm heat-set inserts (5.0 mm OD).
- **Battery holder / caster.** 4 x M3 at (80 | 100, 22) and (80 | 100, 98), 2 x M3 at (72 | 108, 170).
- **Cables.** Two slots for the motor leads, four corner openings (front two for the power leads), zip-tie slot pairs.

## Battery holder

- Closed tunnel for a 3S LiPo (145 x 46 x 29): inside 147 x 49 x 32, 3 mm walls, flush against the plate. Open at
  the front, closed at the back; the front end sticks out 11 mm past the plate edge so the caster stays under it.
- 4 x M3 up through the tunnel top into the plate (countersunk inside for flat heads; low-profile cap screws also
  work), reached with a driver through holes in the tunnel bottom; 2 x M3 from the plate top into captive nuts in
  the tower flange. Vent slots top and bottom.
- Caster tower: 56 mm disc whose caster face is 38.5 mm below the plate (plate underside 60 mm above the floor),
  3 holes for screws 30 mm apart, gussets.
- Gate ears take M3 heat-set inserts (4.3 mm OD, 3.7 mm holes). The printed holder is v3 (holes drilled 5/32").

## History

v1-v15 of the plate and v1-v5 of the holder were worked out on 2026-12-04/05: the wall tabs were briefly dropped
and then restored for the masks, the bracket pattern was turned 90 degrees and later copied exactly from
`motorPlate-dual`, nut pockets were replaced by heat-set bosses, and the insert holes went from 5.6 to 4.3 mm
after the v14 print. The plate as built is v14 with the inserts epoxied; v15 has the corrected insert holes.
