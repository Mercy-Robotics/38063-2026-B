package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.autonomy.TruthWorld;
import org.firstinspires.ftc.teamcode.sim.ball.BallLaunch;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

import java.util.Arrays;

/** Both AUTO routes fire the preloads with every fire check on: the INIT gyro zero leaves the pose trusted. */
public class AutoFiresSimTest {
    private static final int PRELOADS = 4;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void thePlannerFires() {
        fires(0);
    }

    @Test
    public void theScriptFires() {
        fires(1);
    }

    /** No tag ever seen: no recent fix, so nothing is fired. */
    @Test
    public void withTheTagsOffNothingIsFired() {
        for (int choice = 0; choice <= 1; choice++) {
            assertEquals("choice " + choice + ": shots", 0, run(choice, 1, false).launches);
        }
    }

    /** The turret loses its zero at START, re-homes on the real stop, and the tags confirm it: every preload goes. */
    @Test
    public void afterAReHomeTheTagsConfirmEveryPreloadGoes() {
        for (int seed = 1; seed <= MatchRunner.seeds(3, 20); seed++) {
            MatchRunner r = run(0, seed, true, 0.0);
            assertEquals("seed " + seed, PRELOADS, r.world.balls().launcher().launches);
        }
    }

    /** As above with something in the turret's way: nothing is fired by that wrong zero, and the tags throw it out. */
    @Test
    public void afterAReHomeOnAnObstacleNothingIsFired() {
        for (double shortDeg : new double[] {20.0, 60.0, 120.0}) {
            for (int seed = 1; seed <= MatchRunner.seeds(1, 5); seed++) {
                MatchRunner r = run(0, seed, true, shortDeg);
                assertEquals(shortDeg + " deg", 0, r.world.balls().launcher().launches);
                assertFalse(shortDeg + " deg, seed " + seed, r.robot.state().sup.turretZeroValid);
            }
        }
    }

    /** Every preload is launched into the CELL that is up; nightly prints the worst and the middle run. */
    private static void fires(int choice) {
        int[] made = new int[MatchRunner.seeds(2, 20)];
        for (int i = 0; i < made.length; i++) {
            BallLaunch l = run(choice, i + 1, true);
            made[i] = l.made;
            assertEquals("choice " + choice + ", seed " + (i + 1) + ": shots", PRELOADS, l.launches);
        }
        Arrays.sort(made);
        System.out.println("AUTO preloads, choice " + choice + ", " + made.length + " seeds: in the CELL worst "
                + made[0] + ", middle " + made[made.length / 2] + " of " + PRELOADS);
        assertTrue("choice " + choice + ": in the CELL " + Arrays.toString(made),
                made[0] >= PRELOADS - 1 && made[made.length / 2] == PRELOADS);
    }

    /** One AUTO to 15 s from the robot's own start: nothing tells it how the HIVEs stand. */
    private static BallLaunch run(int choice, long seed, boolean tags) {
        return run(choice, seed, tags, Double.NaN).world.balls().launcher();
    }

    /** {@code shortDeg}: the turret loses its zero at START, with an obstacle this far before its stop; NaN for no loss. */
    private static MatchRunner run(int choice, long seed, boolean tags, double shortDeg) {
        TruthWorld truth = new TruthWorld();
        RobotHooks hooks = AutoWiring.hooks(null, KineticPort.NONE, new RobotHooks(), truth);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        SimWorld.Options o = Scenarios.teleopOptions(seed).tags(tags);
        o.start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, KineticPort.NONE, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.world.placeTurretAtZeroStop();
        FieldBalls.matchStart(r.world.balls(), PRELOADS);
        truth.bind(r.world, Alliance.RED, o.redHiveAudUp);
        src.setChoice(choice);
        r.loops(300);
        RobotState s = r.robot.state();
        assertTrue("choice " + choice + ", seed " + seed + ": heading sigma after the INIT zero, deg "
                + Math.toDegrees(s.loc.headingSigmaRad()), s.loc.headingSigmaRad() < Math.toRadians(1.6));
        r.phase(MatchInputs.Phase.RUNNING);
        if (!Double.isNaN(shortDeg)) {
            r.world.turretObstacle(Math.toRadians(shortDeg));
            r.world.turretZeroLoss(Math.toRadians(-70.0));
        }
        while (src.matchTimeS() < 15.0 && r.loopCount() < 20000) {
            r.loop();
            if (choice == 1 && seed == 7 && r.loopCount() % 25 == 0) { // temporary trace
                RobotState n = r.robot.state();
                System.out.println("TRACE t " + src.matchTimeS() + " zero " + n.sup.turretZeroValid + " fire " + n.sup.fire
                        + " why " + n.fire.firstCode + " shots " + r.world.balls().launcher().launches + " rej "
                        + n.loc.lastReject + " sigH " + Math.toDegrees(n.loc.headingSigmaRad()) + " at " + n.loc.xM
                        + " " + n.loc.yM);
            }
        }
        return r;
    }
}
