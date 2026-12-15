package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.IOException;
import java.util.Locale;

import org.junit.Test;

/**
 * Proves the shot rig (M4-PLAN.md 1.2; TEST-PLAN.md 6.10): the perfect-knowledge {@link OraclePolicy} makes at least
 * 98% of the still grid in the nominal world (the world's own shot-to-shot noise is all that is left). If the oracle
 * cannot, the rig, the truth, or the scoring is wrong, and no solver result on this rig means anything. Also checks
 * that the rig is deterministic per seed and that a noise-free world gives every oracle shot.
 */
public class ShotRigOracleTest {
    /** PR set: 36 spots per piece (every range, bearing, and two turret needs); nightly: 200 per piece. */
    private static final int PR_PER_PIECE = 36;

    @Test
    public void oracleMakesStillGridInNominalWorld() throws IOException {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOMINAL, 4141L,
                ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        OraclePolicy oracle = new OraclePolicy(rig);
        int n = ShotScenarios.stillPerPiece(PR_PER_PIECE);
        ShotMonteCarlo mc = ShotScenarios.runStill("oracle-still-nominal", rig, oracle, n);
        mc.write("Oracle policy (perfect knowledge) on the still grid, nominal world, seed 4141.");
        String msg = String.format(Locale.ROOT, "oracle: %d attempts, %d fired, %d made (%.3f of fired)%n%s",
                mc.count(), mc.fired(), mc.made(), mc.makeRateOfFired(), mc.outcomesMarkdown());
        assertEquals(msg, mc.count(), mc.fired());
        assertTrue(msg, mc.makeRateOfAll() >= 0.98);
    }

    @Test
    public void oracleMakesEveryShotWithNoiseOff() {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 5L,
                ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        rig.sigmaPosM = 0;
        rig.sigmaHeadingRad = 0;
        OraclePolicy oracle = new OraclePolicy(rig);
        ShotMonteCarlo mc = ShotScenarios.runStill("oracle-still-noise-off", rig, oracle, 18);
        assertEquals(mc.outcomesMarkdown(), mc.count(), mc.made());
    }

    @Test
    public void rigIsDeterministicPerSeed() {
        ShotMonteCarlo a = runSmall(99L);
        ShotMonteCarlo b = runSmall(99L);
        assertEquals(a.count(), b.count());
        for (int i = 0; i < a.count(); i++) {
            ShotMonteCarlo.Row ra = a.rows.get(i);
            ShotMonteCarlo.Row rb = b.rows.get(i);
            assertEquals(ra.made, rb.made);
            assertEquals(ra.latM, rb.latM, 0.0);
            assertEquals(ra.vertM, rb.vertM, 0.0);
            assertEquals(ra.loopsToFire, rb.loopsToFire);
        }
    }

    private static ShotMonteCarlo runSmall(long seed) {
        ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, seed, ShotTruthWorld.RobotValues.fromRobot());
        ShotRig rig = new ShotRig(w);
        return ShotScenarios.runStill("det", rig, new OraclePolicy(rig), 6);
    }
}
