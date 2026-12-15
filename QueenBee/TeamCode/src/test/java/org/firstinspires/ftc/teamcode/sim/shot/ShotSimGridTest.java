package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.IOException;
import java.util.Locale;

import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

/**
 * The shot grid gates (TEST-PLAN.md 6.10; M4-PLAN.md 1.2): the robot's solver and fire gate ({@code SolverPolicy}) on
 * the rig in the drawn world, scored over ATTEMPTS as the plan words them ("90% or more score", "80% or more score"), so a
 * policy that refuses most shots fails (M4 review). Still grid (the field-reachable spots, 1.0 to 2.0 m;
 * {@link ShotScenarios#FIELD_SPOTS}): at least 90% of attempts made. Moving grid (inside the starting caps,
 * {@link ShotScenarios#CAP_SHARE}): at least 80% of attempts made [est]. Both also hold the make rate of the fired shots
 * (90% and 80%). PR: 36 still and 24 moving spots per piece; nightly: 200 of each. The policy's stand-in refit is part
 * of what is measured (SolverPolicy; docs/m4/M4-REPORT.md).
 */
public class ShotSimGridTest {
    @Before
    public void wired() {
        Assume.assumeTrue("the solver policy arrives in CORE phase B", ShotSimGate.WIRED);
    }

    @Test
    public void stillGrid() throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 6101L, ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        ShotPolicy solver = ShotScenarios.solverPolicy(rig);
        assertNotNull("WIRED but no sim.shot.SolverPolicy", solver);
        ShotMonteCarlo mc = ShotScenarios.runStill("shots-still-grid", rig, solver, ShotScenarios.stillPerPiece(36));
        mc.write("shots-still-grid: solver policy, drawn world, seed 6101.");
        String msg = summary(mc);
        assertTrue(msg, mc.makeRateOfAll() >= 0.90);
        assertTrue(msg, mc.makeRateOfFired() >= 0.90);
    }

    @Test
    public void movingGrid() throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 6102L, ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        ShotPolicy solver = ShotScenarios.solverPolicy(rig);
        assertNotNull("WIRED but no sim.shot.SolverPolicy", solver);
        int n = ShotScenarios.nightly() ? 200 : 24;
        ShotMonteCarlo mc = ShotScenarios.runMoving("shots-moving-grid", rig, solver, n);
        mc.write(String.format(Locale.ROOT, "shots-moving-grid: solver policy, drawn world, %.2f m/s across, %.2f m/s "
                + "along, %.0f deg/s, seed 6102.", ShotScenarios.MOVING_SPEED_MPS, ShotScenarios.MOVING_RADIAL_MPS,
                ShotScenarios.MOVING_YAW_DEG_S));
        String msg = summary(mc);
        assertTrue(msg, mc.makeRateOfAll() >= 0.80);
        assertTrue(msg, mc.makeRateOfFired() >= 0.80);
    }

    private static String summary(ShotMonteCarlo mc) {
        return String.format(Locale.ROOT, "%s: %d attempts, %d fired, %d made (%.3f of attempts, %.3f of fired)%n%s",
                mc.name, mc.count(), mc.fired(), mc.made(), mc.makeRateOfAll(), mc.makeRateOfFired(),
                mc.outcomesMarkdown());
    }
}
