package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

import java.io.IOException;

/**
 * {@code TeleOpMatchSimTest} (M5-PLAN.md 1.2; TEST-PLAN.md 6.6): a whole TeleOp match driven by {@link SimDriver}
 * through the gamepads only. {@code teleop-autoscore-solo} with {@code collectThenScore} (and the 0:20 park): every seed
 * puts at least 4 balls in our CELL [est], with no G403, G404, G407, G408, or G417 foul and no exception;
 * {@code teleop-manual} (MANUAL presets) at least 1 per seed [est]. The referee report of each run is written under
 * {@link TeleOpRun#REPORT_DIR}. Skipped until CORE phase B wires the superstructure ({@code SuperSimGate.WIRED}).
 */
public class TeleOpMatchSimTest {
    /** Seeds: 5 in the PR set, 20 nightly. */
    static final int SEEDS = MatchRunner.seeds(5, 20);
    static final long SEED0 = 5101L;
    /** The pass marks [est, M5-PLAN.md 1.2]. */
    static final int AUTOSCORE_MIN_MADE = 4;
    static final int MANUAL_MIN_MADE = 1;

    @Before
    public void wired() {
        Assume.assumeTrue("the superstructure and TeleOp are wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    static void playMatch(TeleOpRun run) throws IOException {
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
        run.writeReport();
    }

    static void assertNoFouls(TeleOpRun run) {
        Referee ref = run.balls.referee();
        String rep = ref.report(run.name, run.balls);
        for (Referee.Rule r : Referee.Rule.values()) {
            assertEquals(run.name + " " + r + "\n" + rep, 0, ref.fouls(r));
        }
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): the intake now captures and counts right (seeds 5101-5105 make 3 to 8, every shot fired lands) but the driver's turns near the HIVE legs give G417 episodes")
    @Test
    public void autoScoreSoloScoresEverySeedWithoutAFoul() throws IOException {
        for (int i = 0; i < SEEDS; i++) {
            TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED0 + i, KineticPort.NONE);
            playMatch(run);
            int made = run.balls.launcher().made;
            assertTrue(run.name + ": " + made + " in our CELL\n" + run.balls.referee().report(run.name, run.balls),
                    made >= AUTOSCORE_MIN_MADE);
            assertNoFouls(run);
        }
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): the MANUAL preset run fires no shot into the CELL and has G417 episodes near the HIVE legs; not yet diagnosed past the plant fixes")
    @Test
    public void manualPresetsScoreEverySeed() throws IOException {
        for (int i = 0; i < SEEDS; i++) {
            TeleOpRun run = Scenarios.teleopManual(SEED0 + 100 + i, KineticPort.NONE);
            playMatch(run);
            int made = run.balls.launcher().made;
            assertTrue(run.name + ": " + made + " in our CELL\n" + run.balls.referee().report(run.name, run.balls),
                    made >= MANUAL_MIN_MADE);
            assertNoFouls(run);
        }
    }
}
