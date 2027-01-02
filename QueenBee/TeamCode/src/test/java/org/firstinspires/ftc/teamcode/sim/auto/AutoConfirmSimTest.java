package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.autonomy.TruthWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.telemetry.AutoDisplay;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** AUTO from where the team really sets the turret, its +200 stop: with the hand confirm and without it. */
public class AutoConfirmSimTest {
    private static final int PRELOADS = 4;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void confirmedOnTheStartStopAutoFiresItsPreloadsAsSoonAsBefore() {
        for (int choice = 0; choice <= 1; choice++) {
            Run before = new Run(choice, false, false);
            before.play(15.0);
            Run now = new Run(choice, true, true);
            // on the stop the camera may face no tag in INIT
            assertTrue(AutoDisplay.turretLine(now.r.robot.state().sup, true)
                    .matches("Turret confirmed\\.|Turret set by hand, no tag yet\\."));
            double[] tagS = {Double.NaN};
            now.each = () -> {
                if (Double.isNaN(tagS[0]) && !now.r.robot.state().sup.turretUntagged) {
                    tagS[0] = now.src.matchTimeS();
                }
            };
            now.play(15.0);
            System.out.println("AUTO choice " + choice + " a tag agreed at " + tagS[0] + " s");
            System.out.println("AUTO choice " + choice + " first shot, s: on -200 unconfirmed " + before.firstShotS
                    + ", on +200 confirmed " + now.firstShotS);
            assertEquals("choice " + choice, PRELOADS, now.shots());
            // the turret has the other half of its range to cross first
            assertTrue(now.firstShotS + " after " + before.firstShotS, now.firstShotS <= before.firstShotS + 2.0);
        }
    }

    @Test
    public void unconfirmedOnTheStartStopNothingIsFiredBeforeTheReHomeFindsTheZero() {
        Run run = new Run(0, true, false);
        assertTrue(AutoDisplay.turretLine(run.r.robot.state().sup, true).startsWith("TURRET NOT CONFIRMED"));
        run.play(29.0);
        System.out.println("AUTO unconfirmed on +200: zero at " + run.zeroS + " s, first shot " + run.firstShotS);
        assertTrue("the re-home never finished", !Double.isNaN(run.zeroS) && run.zeroS < 25.0);
        assertFalse("a shot before the zero", run.firstShotS < run.zeroS);
    }

    /** The likeliest mistake: the turret is still on the old stop (-200) and is confirmed as +200. */
    @Test
    public void aTurretLeftOnTheOldStopNeverShootsByThatZero() {
        Run run = new Run(0, false, true);
        double[] atStopPower = {0.0};
        double[] atStopS = {0.0};
        double[] wrongShotS = {Double.NaN};
        run.each = () -> {
            if (run.shots() > 0 && Double.isNaN(wrongShotS[0])) {
                wrongShotS[0] = Math.abs(run.errorDeg()) > 6.0 ? run.src.matchTimeS() : -1.0;
            }
            double deg = Math.toDegrees(run.r.world.turretRad());
            double p = run.r.world.turretPower();
            if (deg < -199.5 && p < 0.0 && run.r.robot.state().sup.turretZeroValid) {
                atStopPower[0] = Math.max(atStopPower[0], -p);
                atStopS[0] += 0.02;
            }
        };
        run.play(29.0);
        System.out.println("AUTO confirmed on the old stop: power into it " + atStopPower[0] + " for " + atStopS[0]
                + " s, first shot " + run.firstShotS + ", zero " + run.r.robot.state().sup.zero);
        assertTrue("first shot by a zero 400 deg wrong", Double.isNaN(wrongShotS[0]) || wrongShotS[0] < 0.0);
        assertTrue("power into the stop " + atStopPower[0], atStopPower[0] <= 0.2 + 1e-9);
    }

    /** Confirmed part way round: it can turn there, so only the tags can tell. */
    @Test
    public void aConfirmPartWayRoundIsCaughtByTheTagsBeforeAnyShot() {
        for (double deg : new double[] {0.0, 90.0, 180.0}) {
            Run run = new Run(0, false, false);
            run.r.world.placeTurretAt(deg);
            run.r.loops(5);
            run.r.parts.gamepads.script.buttons[0] = GamepadInputs.RIGHT_STICK_BUTTON;
            run.r.loops(100);
            run.r.parts.gamepads.script.buttons[0] = 0;
            run.r.loops(100);
            String init = run.r.robot.state().sup.zero.name();
            double[] stopS = {0.0};
            double[] stopPower = {0.0};
            int[] wrongShots = {0};
            int[] shots = {0};
            run.each = () -> {
                SuperState s = run.r.robot.state().sup;
                if ((run.k++ % 100) == 0) System.out.println("T " + run.src.matchTimeS() + " err " + run.errorDeg() + " untag " + s.turretUntagged + " zero " + s.zero + " rh " + s.rehome + " tries " + s.rehomeTries + " poseH " + Math.toDegrees(run.r.robot.state().headingRad) + " trueH " + Math.toDegrees(run.r.world.chassis.headingRad) + " x " + run.r.robot.state().xM + "/" + run.r.world.chassis.xM + " y " + run.r.robot.state().yM + "/" + run.r.world.chassis.yM + " tur " + Math.toDegrees(run.r.world.turretRad()));
                double truth = Math.toDegrees(run.r.world.turretRad());
                if (run.shots() > shots[0] && (!s.turretZeroValid || Math.abs(run.errorDeg()) > 6.0)) {
                    wrongShots[0]++;
                }
                shots[0] = run.shots();
                double p = run.r.world.turretPower();
                if (Math.abs(truth) > 199.5 && p * truth > 0.0) {
                    stopS[0] += 0.02;
                    stopPower[0] = Math.max(stopPower[0], Math.abs(p));
                }
            };
            run.play(29.0);
            System.out.println("AUTO confirmed at " + deg + ": zero in INIT " + init + ", at the end "
                    + run.r.robot.state().sup.zero + ", into a stop " + stopPower[0] + " for " + stopS[0]
                    + " s, shots " + run.shots() + ", by a wrong zero " + wrongShots[0] + ", error at the end "
                    + Math.round(run.errorDeg()));
            assertEquals("at " + deg, 0, wrongShots[0]);
            assertTrue("at " + deg + ": into a stop for " + stopS[0], stopS[0] < 0.5);
        }
    }

    /** The confirm takes the turret and lift zeros; the seeded start pose stays. */
    @Test
    public void theConfirmLeavesPositionAndHeadingAlone() {
        Run plain = new Run(0, true, false);
        Run confirmed = new Run(0, true, true);
        assertEquals(plain.r.robot.state().xM, confirmed.r.robot.state().xM, 0.005);
        assertEquals(plain.r.robot.state().yM, confirmed.r.robot.state().yM, 0.005);
        assertEquals(plain.r.robot.state().headingRad, confirmed.r.robot.state().headingRad, 0.01);
        assertEquals(plain.r.robot.state().poseValid, confirmed.r.robot.state().poseValid);
    }

    @Test
    public void aConfirmAfterStartDoesNothing() {
        Run run = new Run(0, true, false);
        run.r.parts.gamepads.script.buttons[0] = GamepadInputs.RIGHT_STICK_BUTTON;
        run.play(3.0);
        assertFalse(run.r.robot.state().sup.turretZeroValid);
    }

    private static final class Run {
        final MatchRunner r;
        final AutoRequestSource src;
        double zeroS = Double.NaN;
        double firstShotS = Double.NaN;
        Runnable each = () -> { };

        Run(int choice, boolean startStop, boolean confirm) {
            TruthWorld truth = new TruthWorld();
            RobotHooks hooks = AutoWiring.hooks(null, KineticPort.NONE, new RobotHooks(), truth);
            src = (AutoRequestSource) hooks.requests;
            SimWorld.Options o = Scenarios.teleopOptions(1).tags(true);
            o.start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
            r = new MatchRunner(o, SimTiming.Mode.CHARGED, KineticPort.NONE, hooks);
            r.kind(MatchInputs.Kind.AUTO);
            if (startStop) {
                r.world.placeTurretAtStartStop();
            } else {
                r.world.placeTurretAtZeroStop();
            }
            FieldBalls.matchStart(r.world.balls(), PRELOADS);
            truth.bind(r.world, Alliance.RED, o.redHiveAudUp);
            src.setChoice(choice);
            r.loops(100);
            if (confirm) {
                r.parts.gamepads.script.buttons[0] = GamepadInputs.RIGHT_STICK_BUTTON;
                r.loops(100);
                r.parts.gamepads.script.buttons[0] = 0;
            } else {
                r.loops(100);
            }
            r.loops(100);
        }

        /** The turret angle the robot believes, less the true one. */
        double errorDeg() {
            SuperState s = r.robot.state().sup;
            return Math.toDegrees(s.turretZeroRad + r.robot.inputs().turret.rawCounts / QbConfig.Turret.COUNTS_PER_RAD
                    - r.world.turretRad());
        }

        int k;
        int shots() {
            return r.world.balls().launcher().launches;
        }

        void play(double seconds) {
            r.phase(MatchInputs.Phase.RUNNING);
            while (src.matchTimeS() < seconds && r.loopCount() < 20000) {
                r.loop();
                each.run();
                SuperState s = r.robot.state().sup;
                if (Double.isNaN(zeroS) && s.turretZeroValid) {
                    zeroS = src.matchTimeS();
                }
                if (Double.isNaN(firstShotS) && shots() > 0) {
                    firstShotS = src.matchTimeS();
                }
            }
        }
    }
}
