# Shot practice

Do these in order. Exit speed costs the most shots by far.

## 1. Exit speed on video, within 2%

Into a net, film 10 shots of each ball at 240 fps with a ruler in the picture. Divide the real ball speed by the speed the
robot expected, and multiply `Shot.ETA0_POLLEN` or `Shot.ETA0_NECTAR` by it. Each ball has its own value. This is the last
check before you shoot at the HIVE.

## 2. QB Shot Practice, 30 shots per ball

1. Put the turret 1.5 m from the up CELL (the Driver Station shows the distance). Use new spots at that distance, not
   other distances: in the simulator 1.5 m alone also fixed every other distance.
2. Hold RT to fire one ball. The robot holds fire until someone marks it on the D-pad, on either gamepad:

   | Press | The ball |
   |---|---|
   | Right: good | Went in, even if it popped back out |
   | Down: short | Fell short or hit below the opening |
   | Up: long | Flew over the CELL |
   | Left: top edge | Hit the top edge and dropped in front. **It looks short, but it is too fast** |
   | LT: skip | Missed to the side, hit another ball, or nobody saw it |

3. After every 5 marks the robot uses the new value and both gamepads buzz twice. Some groups say `fast on purpose` or
   `slow on purpose`. Misses there are expected, and they show the robot where the edges are. Mark what you see.
4. The OpMode stops shooting after 2 minutes. Press STOP, reload, and start it again: it goes on where it was.
5. A ball with fewer than 30 marks goes back to its old value at STOP.
6. When both are done, save the values with Write to code in Kinetic. Otherwise they are gone when the app restarts.

One or two wrong presses do no harm. If you lose count of them, restart the app and begin again. One session can change a
value by 20% at most, or 15% for wear. If it ends near that limit, look for a mechanical cause first.

**Worn wheels.** Once both balls have been learned, run it again with 30 shots of either ball. Both values change together,
because it is one wheel. If one ball was never learned, do all 30 shots of both.

## 3. Spread

Measure it as in the [field runbook](FIELD-RUNBOOK.md), section 2. Practice cannot fix a wide spread.

## 4. Bounce in a loaded CELL

Drop each ball from 1 m onto balls in a CELL and film the rebound. Bounce is the square root of rebound height over drop
height. Up to about 0.60 costs nothing. Above that, shots come back out, and no speed setting fixes it.

## Proof

Shoot 20 still shots of each ball from three distances. Expect at least 18 of 20 in.
