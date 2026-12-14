package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Hood;
import org.firstinspires.ftc.teamcode.config.QbTuning.Shooter;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

/**
 * Shot table lookup (POLLEN and NECTAR, low and raised) and the selector. Restored by the M0 review (spec M3, rules m6): the
 * test travels with ShotTable (PORT-MAP.md P5) and retires with it in M4.
 */
public class ShotTableTest {
    @Test
    public void exactRowsComeBackUnchanged() {
        ShotTable t = new ShotTable(Shooter.SHOT_TABLE);
        for (double[] row : Shooter.SHOT_TABLE) {
            ShotTable.Shot s = t.lookup(row[0]);
            assertEquals(row[1], s.hoodDeg, 1e-9);
            assertEquals(row[2], s.rpm, 1e-9);
            assertTrue(s.inRange);
        }
    }

    @Test
    public void interpolatesBetweenRows() {
        ShotTable t = new ShotTable(new double[][]{{40, 70, 1700}, {60, 60, 1900}});
        ShotTable.Shot s = t.lookup(50);
        assertEquals(65.0, s.hoodDeg, 1e-9);
        assertEquals(1800.0, s.rpm, 1e-9);
        assertTrue(s.inRange);
    }

    @Test
    public void sortsRowsAndClampsOutsideTheTable() {
        ShotTable t = new ShotTable(new double[][]{{60, 60, 1900}, {40, 70, 1700}});
        ShotTable.Shot near = t.lookup(10);
        assertEquals(1700.0, near.rpm, 1e-9);
        assertFalse(near.inRange);
        ShotTable.Shot far = t.lookup(500);
        assertEquals(1900.0, far.rpm, 1e-9);
        assertFalse(far.inRange);
        assertFalse(t.lookup(Double.NaN).inRange);
    }

    @Test
    public void rpmRisesWithRangeInEveryTable() {
        double[][][] all = {Shooter.SHOT_TABLE, Shooter.SHOT_TABLE_RAISED, Shooter.SHOT_TABLE_NECTAR,
                Shooter.SHOT_TABLE_NECTAR_RAISED};
        for (double[][] rows : all) {
            ShotTable t = new ShotTable(rows);
            double last = 0;
            for (double r = t.minRangeIn(); r <= t.maxRangeIn(); r += 5) {
                double rpm = t.lookup(r).rpm;
                assertTrue(rpm >= last);
                last = rpm;
            }
        }
    }

    @Test
    public void selectorPicksTheTableForTheBallAndLift() {
        assertEquals(Shooter.SHOT_TABLE[0][2], ShotSelector.select(BallType.POLLEN, false, 40).rpm, 1e-9);
        assertEquals(Shooter.SHOT_TABLE_RAISED[0][2], ShotSelector.select(BallType.POLLEN, true, 40).rpm, 1e-9);
        assertEquals(Shooter.SHOT_TABLE_NECTAR[0][2], ShotSelector.select(BallType.OWN_NECTAR, false, 40).rpm, 1e-9);
        assertEquals(Shooter.SHOT_TABLE_NECTAR_RAISED[0][2], ShotSelector.select(BallType.OWN_NECTAR, true, 40).rpm, 1e-9);
        assertEquals(Shooter.SHOT_TABLE[0][2], ShotSelector.select(BallType.UNKNOWN, false, 40).rpm, 1e-9);
    }

    @Test
    public void hoodStaysInsideItsStops() {
        for (double r = 0; r <= 200; r += 2) {
            double h = ShotSelector.select(BallType.POLLEN, false, r).hoodDeg;
            assertTrue(h >= Hood.MIN_DEG && h <= Hood.MAX_DEG);
        }
    }

    @Test
    public void nectarNeedsTheWiderReadyBand() {
        assertTrue(ShotSelector.readyBand(BallType.OWN_NECTAR) > ShotSelector.readyBand(BallType.POLLEN));
    }
}
