package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.autonomy.TruthWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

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

    private static void fires(int choice) {
        for (long seed = 1; seed <= 2; seed++) {
            TruthWorld truth = new TruthWorld();
            RobotHooks hooks = AutoWiring.hooks(null, KineticPort.NONE, new RobotHooks(), truth);
            AutoRequestSource src = (AutoRequestSource) hooks.requests;
            SimWorld.Options o = Scenarios.teleopOptions(seed);
            o.start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
            MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, KineticPort.NONE, hooks);
            r.kind(MatchInputs.Kind.AUTO);
            r.robot.localization().hives().assume(TagMap.HIVE_RED, o.redHiveAudUp);
            r.robot.localization().hives().assume(TagMap.HIVE_BLUE, o.blueHiveAudUp);
            r.world.placeTurretAtZeroStop();
            FieldBalls.matchStart(r.world.balls(), PRELOADS);
            truth.bind(r.world, Alliance.RED, o.redHiveAudUp);
            src.setChoice(choice);
            r.loops(300);
            RobotState s = r.robot.state();
            String at = "choice " + choice + ", seed " + seed;
            assertTrue(at + ": heading sigma after the INIT zero, deg " + Math.toDegrees(s.loc.headingSigmaRad()),
                    s.loc.headingSigmaRad() < Math.toRadians(1.6));
            r.phase(MatchInputs.Phase.RUNNING);
            while (src.matchTimeS() < 15.0 && r.loopCount() < 20000) {
                r.loop();
            }
            assertEquals(at + ": shots", PRELOADS, r.world.balls().launcher().launches);
        }
    }
}
