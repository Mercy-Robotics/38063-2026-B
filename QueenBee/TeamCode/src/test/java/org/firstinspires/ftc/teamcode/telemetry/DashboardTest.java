package org.firstinspires.ftc.teamcode.telemetry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.kinetic.Kinetic;
import com.kinetic.KineticRoles;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** The dashboard pages get the robot's data in practice and nothing in competition mode (R704). */
public class DashboardTest {
    private static final KineticPort LIVE = new KineticPort() {
        @Override
        public boolean live() {
            return true;
        }

        @Override
        public boolean isCompetitionMode() {
            return Kinetic.isCompetitionMode();
        }
    };

    /** An unmeasured shovel is never powered, so it has no goal to publish. */
    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Before
    public void clear() {
        Kinetic.competitionMode(false);
        for (Topic t : KineticCore.get().topics().all()) {
            KineticCore.get().topics().remove(t.name);
        }
    }

    @After
    public void practiceAgain() {
        Kinetic.competitionMode(false);
    }

    private static TeleOpRun run(double seconds) {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(11, LIVE);
        run.init(2.0);
        run.start();
        run.play(seconds);
        return run;
    }

    private static boolean has(String prefix) {
        for (Topic t : KineticCore.get().topics().all()) {
            if (t.name.startsWith(prefix)) {
                return true;
            }
        }
        return false;
    }

    private static void role(String topic, String role) {
        Topic t = KineticCore.get().topics().get(topic);
        assertNotNull(topic, t);
        assertEquals(topic, role, t.meta().get("role"));
    }

    @Test
    public void practicePublishesEveryPage() {
        TeleOpRun run = run(20.0);
        // The loop guard hides a throw, so call it bare too.
        Dashboard bare = new Dashboard(run.runner.robot);
        for (int i = 0; i < 4; i++) {
            run.play(0.05);
            bare.publish();
        }
        for (String p : new String[]{"Robot", "Drive", "Limelight", "Front", "WallFront", "WallRear", "Hood", "Shovel",
                "Super/", "Pose/"}) {
            assertTrue(p + " is published", has(p));
        }
        role("Indexer/HasPiece", KineticRoles.GAME_PIECE);
        role("Indexer/HeldPollen", KineticRoles.HELD_COUNT);
        role("Shooter/ShotsPollen", KineticRoles.LAUNCH_COUNT);
        role("Score/TipsRed", KineticRoles.SCORE_COUNT);
    }

    @Test
    public void competitionModePublishesNothing() {
        Kinetic.competitionMode(true);
        int before = KineticCore.get().topics().size();
        run(5.0);
        for (String p : new String[]{"Super/", "Pose/", "Indexer/Held", "Limelight/", "WallFront"}) {
            assertTrue(p + " stays unpublished", !has(p));
        }
        assertEquals(before, KineticCore.get().topics().size());
    }

    @Test
    public void everyScriptDrawsForBothAlliances() {
        AutoDisplay d = new AutoDisplay();
        for (Alliance a : Alliance.values()) {
            d.route(null, "Planner", a, new Pose2(9.0, 60.0, 0.0));
            for (TaskScript s : TaskScripts.all()) {
                d.route(s, "script", a, new Pose2(9.0, 60.0, 0.0));
            }
        }
        assertTrue(!KineticCore.get().topics().all().isEmpty());
    }
}
