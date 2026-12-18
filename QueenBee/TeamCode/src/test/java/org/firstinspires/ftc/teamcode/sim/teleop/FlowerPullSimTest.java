package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ShovelPlant;
import org.firstinspires.ftc.teamcode.sim.ball.FlowerDrain;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

/**
 * {@code FlowerPullSimTest} (M5-PLAN.md 1.2 and 5; SHOVEL-SPEC-v2, provisional [VERIFY SHOVEL-v2]):
 * {@code teleop-flower-pull} holds LT at a FLOWER with an empty robot: the shovel sweeps out, the robot docks, the bail
 * seats at INSERT, the staged drain hands the stack in, 4 are counted with the transitive stack never over 4 (G407),
 * the robot backs off, and the shovel ends at GATE (balls aboard). Refused (the bail never passes GATE, no stack taken)
 * with a ball held, and with the pockets not known empty (no count entered in INIT). FLOWER only. Skipped until CORE
 * phase B.
 */
public class FlowerPullSimTest {
    static final long SEED = 5601L;
    /** The bail angles that mean "swept out" and "at GATE" (deg) [VERIFY SHOVEL-v2]. */
    static final double SWEPT_DEG = 100.0;
    static final double GATE_DEG = ShovelPlant.GATE_ALPHA_DEG;

    @Before
    public void wired() {
        Assume.assumeTrue("the shovel machine and the FLOWER assist are wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): driveTo's proportional push squares under the drive's 0.06 power dead zone, so the robot stops about 0.2 m short of the FLOWER standoff and never holds LT")
    @Test
    public void anEmptyRobotPullsAStackInOrder() {
        TeleOpRun run = Scenarios.teleopFlowerPull(SEED, 0, true, KineticPort.NONE);
        final long[] swept = {Long.MIN_VALUE};
        final long[] docked = {Long.MIN_VALUE};
        final long[] inserted = {Long.MIN_VALUE};
        final long[] drained = {Long.MIN_VALUE};
        final long[] backedOff = {Long.MIN_VALUE};
        final double[] minAlpha = {180.0};
        run.perLoop(() -> {
            FlowerDrain fd = run.balls.drain();
            long t = run.nowNs();
            double a = run.world.shovelAlphaDeg();
            minAlpha[0] = Math.min(minAlpha[0], a);
            if (swept[0] == Long.MIN_VALUE && a < SWEPT_DEG) {
                swept[0] = t;
            }
            boolean isDocked = fd.dockedFlower(run.balls.robot()) >= 0;
            if (docked[0] == Long.MIN_VALUE && isDocked) {
                docked[0] = t;
            }
            if (inserted[0] == Long.MIN_VALUE && fd.inserts > 0) {
                inserted[0] = t;
            }
            if (drained[0] == Long.MIN_VALUE && fd.drainedTotal >= FlowerDrain.START_POLLEN) {
                drained[0] = t;
            }
            if (drained[0] != Long.MIN_VALUE && backedOff[0] == Long.MIN_VALUE && !isDocked) {
                backedOff[0] = t;
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(25.0);
        assertTrue("never swept out", swept[0] != Long.MIN_VALUE);
        assertTrue("never docked", docked[0] != Long.MIN_VALUE);
        assertTrue("never seated at INSERT: " + minAlpha[0], minAlpha[0] < ShovelPlant.INSERT_ALPHA_DEG + 3.0);
        assertTrue("no stack lifted", inserted[0] != Long.MIN_VALUE);
        assertTrue("the stack did not drain", drained[0] != Long.MIN_VALUE);
        assertTrue("never backed off", backedOff[0] != Long.MIN_VALUE);
        assertTrue("out of order", swept[0] <= docked[0] && docked[0] <= inserted[0] && inserted[0] <= drained[0]
                && drained[0] <= backedOff[0]);
        assertEquals("4 aboard", FlowerDrain.START_POLLEN, run.balls.path().count());
        assertEquals("4 counted", FlowerDrain.START_POLLEN, run.probe.integer("heldCount"));
        assertEquals("never over 4 with the transitive stack", 0, run.balls.referee().fouls(Referee.Rule.G407));
        assertEquals("GATE with balls aboard", GATE_DEG, run.world.shovelAlphaDeg(), 3.0);
    }

    @Test
    public void aBallHeldRefusesThePull() {
        refused(Scenarios.teleopFlowerPull(SEED + 1, 1, true, KineticPort.NONE));
    }

    @Test
    public void pocketsNotKnownEmptyRefuseThePull() {
        refused(Scenarios.teleopFlowerPull(SEED + 2, 0, false, KineticPort.NONE));
    }

    private static void refused(TeleOpRun run) {
        final double[] minAlpha = {180.0};
        run.perLoop(() -> minAlpha[0] = Math.min(minAlpha[0], run.world.shovelAlphaDeg()));
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(20.0);
        assertEquals(run.name + ": a stack was taken", 0, run.balls.drain().inserts);
        assertTrue(run.name + ": the bail went past GATE: " + minAlpha[0], minAlpha[0] >= GATE_DEG - 3.0);
    }
}
