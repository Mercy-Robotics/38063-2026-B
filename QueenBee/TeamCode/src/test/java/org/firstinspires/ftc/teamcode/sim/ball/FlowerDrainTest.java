package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@code FlowerDrainTest} (M5-PLAN.md 1.1 SIM; TEST-PLAN.md 6.3 shovel row; SHOVEL-SPEC-v2 16, provisional): a docked
 * bail at INSERT lifts the whole stack (transitive CONTROL counts all of it), and balls leave the bed only while the bail
 * is tilted into the drain band with the intake roller pulling in, one at a time; backing off leaves the stack in its
 * FLOWER. FLOWER only: the shovel never takes a loose ball. Every number [VERIFY SHOVEL-v2] or [est].
 */
public class FlowerDrainTest {
    /** A drain tilt inside the band for every seed (above the highest start slope, under the docked limit). */
    private static final double DRAIN_DEG = FlowerDrain.START_SLOPE_MAX_DEG + 1.0;

    /** A robot docked on FLOWER {@code f}: facing its axis, the axis 0.07 m past the front face. */
    static RobotTruth.Simple dockedOn(FlowerDrain d, int f) {
        RobotTruth.Simple r = new RobotTruth.Simple();
        double mid = org.firstinspires.ftc.teamcode.config.generated.FieldConfig.FIELD_SIZE_M / 2.0;
        double h = StrictMath.atan2(d.axisY[f] - mid, d.axisX[f] - mid);
        double back = IntakeCapture.HALF_LENGTH_M + 0.07;
        r.heading = h;
        r.x = d.axisX[f] - back * StrictMath.cos(h);
        r.y = d.axisY[f] - back * StrictMath.sin(h);
        return r;
    }

    private static BallWorld docked(RobotTruth.Simple[] out) {
        FlowerDrain probe = new FlowerDrain(1L, false);
        RobotTruth.Simple r = dockedOn(probe, 0);
        BallWorld w = BallWorldTest.world(r);
        out[0] = r;
        return w;
    }

    @Test
    public void everyFlowerIsReachableForADock() {
        FlowerDrain d = new FlowerDrain(1L, false);
        for (int f = 0; f < FlowerDrain.FLOWERS; f++) {
            assertEquals(f, d.dockedFlower(dockedOn(d, f)));
            assertEquals(FlowerDrain.START_POLLEN, d.pollen[f]);
        }
    }

    @Test
    public void insertLiftsTheWholeStackOntoTheBed() {
        RobotTruth.Simple[] r = new RobotTruth.Simple[1];
        BallWorld w = docked(r);
        r[0].shovelAlpha = 0.0;
        BallWorldTest.run(w, 0.1);
        FlowerDrain d = w.drain();
        assertEquals(FlowerDrain.START_POLLEN, d.bedBalls);
        assertEquals(0, d.pollen[0]);
        assertEquals("transitive CONTROL: the stack counts in full", FlowerDrain.START_POLLEN, w.controlled());
        assertEquals(1, d.inserts);
    }

    @Test
    public void nothingLeavesTheBedFlatOrWithTheRollerOffOrPastTheDockedLimit() {
        RobotTruth.Simple[] r = new RobotTruth.Simple[1];
        BallWorld w = docked(r);
        r[0].shovelAlpha = 0.0;
        BallWorldTest.run(w, 0.1);
        r[0].intakeMps = 1.0;
        r[0].indexerMps = 0.5;
        BallWorldTest.run(w, 2.0);
        assertEquals("flat, roller on", 0, w.drain().drainedTotal);
        r[0].intakeMps = 0.0;
        r[0].shovelAlpha = DRAIN_DEG;
        BallWorldTest.run(w, 2.0);
        assertEquals("tilted, roller off", 0, w.drain().drainedTotal);
        r[0].intakeMps = 1.0;
        r[0].shovelAlpha = FlowerDrain.DOCKED_MAX_DEG + 5.0;
        BallWorldTest.run(w, 2.0);
        assertEquals("past the docked limit", 0, w.drain().drainedTotal);
        assertEquals(FlowerDrain.START_POLLEN, w.drain().bedBalls);
    }

    @Test
    public void tiltedWithTheRollerOnTheBallsLeaveOneAtATime() {
        RobotTruth.Simple[] r = new RobotTruth.Simple[1];
        BallWorld w = docked(r);
        r[0].shovelAlpha = 0.0;
        BallWorldTest.run(w, 0.1);
        r[0].intakeMps = 1.0;
        r[0].indexerMps = 0.5;
        r[0].shovelAlpha = DRAIN_DEG;
        FlowerDrain d = w.drain();
        BallWorldTest.run(w, FlowerDrain.FIRST_S - 0.01);
        assertEquals("none before the first ball's time", 0, d.drainedTotal);
        BallWorldTest.run(w, 0.02);
        assertEquals("the first ball", 1, d.drainedTotal);
        assertEquals(DRAIN_DEG, d.startedAtDeg, 0.0);
        BallWorldTest.run(w, FlowerDrain.INTERVAL_S - 0.03);
        assertEquals("one at a time", 1, d.drainedTotal);
        BallWorldTest.run(w, 2.0);
        assertEquals(FlowerDrain.START_POLLEN, d.drainedTotal);
        assertEquals(0, d.bedBalls);
        assertEquals(FlowerDrain.START_POLLEN, w.path().count());
        assertEquals("never more than the stack", FlowerDrain.START_POLLEN, w.referee().maxControlled);
        assertEquals(0, w.referee().fouls(Referee.Rule.G407));
    }

    @Test
    public void backingOffLeavesTheStackInItsFlower() {
        RobotTruth.Simple[] r = new RobotTruth.Simple[1];
        BallWorld w = docked(r);
        r[0].shovelAlpha = 0.0;
        BallWorldTest.run(w, 0.1);
        assertEquals(FlowerDrain.START_POLLEN, w.drain().bedBalls);
        r[0].x -= 0.3 * StrictMath.cos(r[0].heading);
        r[0].y -= 0.3 * StrictMath.sin(r[0].heading);
        BallWorldTest.run(w, 0.1);
        assertEquals(0, w.drain().bedBalls);
        assertEquals(FlowerDrain.START_POLLEN, w.drain().pollen[0]);
        assertEquals(0, w.controlled());
    }

    @Test
    public void aStowedOrGatedShovelNeverTakesAStack() {
        RobotTruth.Simple[] r = new RobotTruth.Simple[1];
        BallWorld w = docked(r);
        r[0].intakeMps = 1.0;
        r[0].shovelAlpha = 180.0;
        BallWorldTest.run(w, 0.5);
        r[0].shovelAlpha = 29.0;
        BallWorldTest.run(w, 0.5);
        assertEquals(0, w.drain().bedBalls);
        assertEquals(0, w.drain().inserts);
    }

    @Test
    public void theSeedDrawsStayInTheirBands() {
        for (long s = 1; s <= 100; s++) {
            FlowerDrain d = new FlowerDrain(s, true);
            assertTrue(d.startSlopeDeg >= FlowerDrain.START_SLOPE_MIN_DEG);
            assertTrue(d.startSlopeDeg <= FlowerDrain.START_SLOPE_MAX_DEG);
            assertTrue(Math.abs(d.intervalS / FlowerDrain.INTERVAL_S - 1.0) <= 0.2 + 1e-12);
        }
    }
}
