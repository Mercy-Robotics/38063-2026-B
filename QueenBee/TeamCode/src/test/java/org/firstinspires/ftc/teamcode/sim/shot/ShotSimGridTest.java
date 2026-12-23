package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertTrue;

import java.io.IOException;
import java.util.Locale;

import org.junit.Test;

/**
 * The robot's solver and fire gate in the drawn world. Scored over attempts, so a policy that refuses most shots fails.
 */
public class ShotSimGridTest {
    @Test
    public void stillGrid() throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, 6101L, ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        SolverPolicy solver = new SolverPolicy(rig);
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
        SolverPolicy solver = new SolverPolicy(rig);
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
