# Measuring our field

`data/field.json` holds game-manual field values only (decision 2026-12-14): each value cites Competition Manual TU13, a
Team Update, or an official FIRST field document (the Field Acceptance Checklist, FAC, or the Event Field Setup Guide,
EFG). Where the manual gives no exact value, the key carries the flag `measure` and a default derived from manual numbers;
its note starts with `[MEASURE` and states the derivation. Three defaults have no manual basis at all and are stated
planning placeholders: `field.wallTop` (12 in), and the positions along the wall in `flower.redWallAxis` and
`flower.audienceAxis` (tile seams). Measure those first. This page says how to measure each of those keys on our own
full field and how to enter the result.

Never copy a number from the official field CAD or from anything measured in it. Those numbers stay out of this repo, and
`tools/guards/check_public.py` fails on them wherever the local field inventory is present.

Until a key is measured, the code uses its default and reports it: `FieldConfig.UNMEASURED_COUNT` and
`FieldConfig.unmeasuredKey(i)` list the keys, and the health report shows one `field <key> [MEASURE]` placeholder for each.

## Frame and units

- Frame F: the origin is the corner where the red alliance wall meets the audience wall, at the inside faces of the
  walls, on the tile top. +x runs toward the blue alliance wall, +y away from the audience, +z up.
- Units: millimeters in `data/field.json` (1 in = 25.4 mm). Write each value to 0.1 mm.
- Every RED value has a BLUE copy by the half turn about the field center, `(x, y) -> (S - x, S - y)` with
  S = `field.size`. The generator computes the blue FLOWERs, so measure the red ones. Then check one blue one against the
  half turn, and write down any difference over 0.5 in.

## Tools

A steel tape measure (marked in 1/16 in or 1 mm), a 4 ft straightedge or level, a carpenter's square, a plumb bob,
calipers with a depth rod, painter's tape for marks, and a helper. Measure each item three times and use the mean. Write
down the spread in the note.

## The [MEASURE] keys

| Key | Default (mm) and its derivation | How to measure on our field |
|---|---|---|
| `field.size` | 3657.6: the manual's nominal 144 in (9.2; 9.1 gives +/- 1 in) | Wall inside face to wall inside face, red wall to blue wall, at three places (near the audience wall, the middle, near the rear wall). Then audience wall to rear wall at three places. Measure at tile height, to the wall panel's face (not to the bottom rail). Use the mean of all six. If x and y differ by more than 0.25 in, write both in the note: the code assumes a square field. |
| `field.railInset` | 0: the manual gives one wall plane (9.2) | Hold the straightedge flat against the wall panel above the bottom rail. At tile height, measure from the straightedge to the rail face that a robot touches. The value is positive when the rail stands into the field. Take two places on each wall. |
| `field.wallTop` | 304.8: 12 in, a round planning bound with no manual basis (the manual gives no wall height to derive one from); the wall-sensor clean-range figures that use it are unverified until this is measured | Tile top to the top edge of the wall, two places on each wall. Also check that the clear panel covers the wall-sensor lens heights (`QbConfig.WallSensors`); write the result in the note. |
| `field.tilePitch` | 609.6: the manual's nominal 24 in (9.2) | Along one row next to a wall, measure from the first seam's center to the last seam's center, then divide by the number of tiles between them. Do one row in x and one in y. |
| `flower.axisFromWall` | 50.8: half the 4 in top opening (9.7), a lower bound, since the opening cannot cross the wall face | For each FLOWER, measure from the wall's inside face to the near and far edges of the top opening, along the wall's normal. The axis is the midpoint of the two edges. Use the mean over all four FLOWERs. |
| `flower.redWallAxis` | (50.8, 1219.2): x = `flower.axisFromWall`; y = 48 in, the tile seam two tiles from the audience wall (24 in tiles, 9.2; the seam is a placeholder with no manual basis: the manual gives no FLOWER position along the wall) | x: as `flower.axisFromWall`, for this FLOWER. y: from the audience wall's inside face to the axis (the midpoint of the top opening's two edges along the wall). |
| `flower.audienceAxis` | (2438.4, 50.8): x = 96 in, the tile seam four tiles from the red wall (a placeholder, as above); y = `flower.axisFromWall` | x: from the red wall's inside face to the axis, along the audience wall. y: as `flower.axisFromWall`, for this FLOWER. |
| `flower.bracketAlongWall` | 203.2: the 4 in opening (9.7) plus 2 in on each side (twice the 1 in drawing tolerance, 9.1). Long on purpose: a longer skip only drops some wall readings, a shorter one lets bracket hits through | Along the wall, at the wall-sensor lens heights, the length of everything the FLOWER puts between the wall and the field (the wall bracket and the FLOWER body), end to end. |
| `flower.basePlateTop` | 10.16: the manual's lower ring, about 0.4 in tall (9.7) | With the calipers' depth rod, from the tile top to the top of the lower ring (base plate), at three places around the ring. |
| `flower.ringUnderside` | 90.17: the 3.55 in Retrieval Opening (9.7) from the tile, the lower of the two readings (the other starts it at the 0.4 in lower ring top, 3.95 in), so the shovel plans with the smaller headroom | From the tile top to the underside of the middle ring, inside the Retrieval Opening, at three places. |
| `hive.redCenterX` | 1514.729: S/2 - 49.46/4 in (the frame is 49.46 in wide in the center of the field, 9.6; each HIVE centered in its half) | Square up from the floor at both side faces of the red HIVE's CELLs (along x). Measure from the red wall's inside face to each mark; the center is the mean. |
| `hive.blueCenterX` | 2142.871: S/2 + 49.46/4 in | As `hive.redCenterX`, for the blue HIVE (still measured from the red wall). |
| `hive.aimOut` | 391.16: 15.4 in = 18.8/2 + 12/2 (the CELLs about 18.8 in apart and 12 in deep, 9.6; reads 18.8 as the gap; the other reading, center to center, gives 18.8/2 = 9.4 in) | With the HIVE at rest, hang the plumb bob from the center of the up CELL's opening. Measure from the audience wall to the plumb point (y_a). Then aimOut = S/2 - y_a for the audience-side CELL (y_a - S/2 for the rear-side CELL). Do both tilt states. |
| `hive.aimZ` | 1536.7: 60.5 in = the 53.5 in lip (FAC 1.13) plus half the 14 in opening (9.6), taking the opening as vertical (the manual gives no tilt; a tilted opening puts the center lower) | From the tile top to the center of the up CELL's opening: the midpoint of the lip and the top edge of the opening. Do both tilt states. |
| `hive.tagRowUp` | (391.16, 1237.615): out = `hive.aimOut`; z = 48.725 in, midway between the 43.95 in pivot (9.6) and the 53.5 in lip (FAC 1.13) | FieldLab (M2) measures the tag poses. By tape: the up CELL's tag sticker center, its height above the tile, and its plumb distance from the center line (y = S/2). |
| `hive.tagRowDown` | (391.16, 946.785): out = `hive.aimOut`; z = 37.275 in, midway between the 30.6 in lowest point (TU01) and the pivot | As `hive.tagRowUp`, for the down CELL. |
| `tag.offsetAlong` | (63.5, 190.5): the 20 in CELL width (9.6) in four equal slots for the four tags (9.9) | Along the sticker (along x), from the sticker center to the centers of the inner and outer tags. FieldLab (M2) checks it. |
| `zone.loadingRed` | (0, 279.4, 2451.1, 3035.3): x 0 to 11 in (FAC 3.4: 11 +/- 0.125 in from the inside of the wall to the far tape edge); y = the 23 in zone (9.3) centered on tile A5 (EFG 8.3) = 96.5 to 119.5 in | x max: red wall inside face to the far edge of the LOADING ZONE tape. y min and y max: from the audience wall's inside face to the near and far outer tape edges. x min stays 0 (the wall bounds the zone). |
| `zone.gardenRed` | (0, 584.2, 0, 50.8): the manual's 23 x 2 in GARDEN in the corner tile (9.3; FAC 3.5 to 3.8) | x max: red wall inside face to the far end of the GARDEN tape. y max: audience wall inside face to the tape's outer edge. If the tape stops short of a wall, x min or y min is that gap. |

Some defaults depend on other keys. `hive.redCenterX` and `hive.blueCenterX` use `field.size`. The FLOWER positions use
`flower.axisFromWall` and the 24 in tiles. If you measure `field.size` or `field.tilePitch` but not the keys that depend
on them, recompute those defaults with the measured value and say so in their notes.

These keys are manual values, not [MEASURE] items: `flower.topOpening` (9.7), `flower.topRingTop` (9.7, FAC 1.7),
`hive.pivotZ` (9.6), `hive.lowestCellZ` (TU01), and `tag.idFirst` (9.9). Check them on our field, and change one only if it
is outside the manual's tolerance. If you do, cite the measurement as below. The ball diameters (`piece.*`) are measured
into `data/measured.json`, not here.

## Entering a measurement

1. Edit the key's record in `data/field.json`:
   - `value`: the measured value in millimeters, frame F.
   - `source`: `"Team measurement YYYY-MM-DD (our field: what was measured)"`.
   - `flags`: remove `"measure"` (delete `flags` if it is then empty).
   - `note`: replace the `[MEASURE ...]` text with the method, the three readings or their spread, and any check that
     failed.

   ```json
   "field.size": {
    "value": 3655.0,
    "unit": "mm",
    "frame": "F",
    "source": "Team measurement 2027-01-05 (our field: wall inside face to inside face, 3 places each way)",
    "note": "x 3654.8 to 3655.3, y 3654.6 to 3655.2; square within 0.1 in"
   }
   ```

   (The numbers in this example are made up.)
2. Run `python tools/qbdata/emit.py`. It regenerates `FieldConfig.java`, `QbConfig.java`, `docs/config-report.md`, and
   (for `field.size`) the `fieldSizeIn` of Kinetic's `kinetic.project.json`;
   the key leaves the unmeasured list (`FieldConfig.UNMEASURED_COUNT` drops by one, `unmeasuredKey(i)` no longer
   returns it), and its `field <key> [MEASURE]` health-report placeholder goes away.
3. Run `sh tools/precheck` (the guard, the Python tests, `emit.py --check`, the Kinetic pin check, and every unit test).
   Golden files that depend on the field (logs, sim runs) may change: update them only with a stated reason.
4. Commit `data/field.json` and the regenerated files together.
