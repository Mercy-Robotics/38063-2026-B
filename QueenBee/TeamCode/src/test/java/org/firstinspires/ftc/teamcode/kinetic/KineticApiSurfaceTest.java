package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;

import com.kinetic.FieldDraw;
import com.kinetic.Kinetic;
import com.kinetic.KineticControls;
import com.kinetic.KineticDrive;
import com.kinetic.KineticGains;
import com.kinetic.KineticGroup;
import com.kinetic.KineticInput;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticMechanismView;
import com.kinetic.KineticOdometry;
import com.kinetic.KineticPoseEstimator;
import com.kinetic.KineticRobot;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTestGuard;
import com.kinetic.KineticTopic;
import com.kinetic.KineticTunable;
import com.kinetic.KineticVision;
import com.kinetic.RoutePlan;
import com.kinetic.TunableListener;
import com.kinetic.adapt.KineticAdapters;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCollision;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticKeepOut;
import com.kinetic.auto.KineticNamedCommands;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticPathfinder;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.kinetic.auto.KineticTrajectoryGenerator;

import java.util.List;

import org.junit.Test;

/**
 * Names every Kinetic class, method, field, and role constant Queen Bee depends on, so a re-pin that removes or renames
 * one fails to compile. {@code com.kinetic.core} and {@code KineticAuto} are left out on purpose: main code may not use
 * them.
 */
public class KineticApiSurfaceTest {
    /** Never called: compiling it is the check. */
    @SuppressWarnings({"unused", "UnusedAssignment"})
    private static void surface() throws Exception {
        // Topics, groups, units, roles
        KineticTopic t = Kinetic.topic("Loop/Ms");
        t = t.units("ms").label("Loop").role(KineticRoles.LOOP_TIME).group("Loop").meta("k", "v").meta("k", 1.0)
                .meta("k", true);
        t.put(1.0);
        t.put(true);
        t.put("text");
        t.put(new double[] {1.0});
        KineticGroup g = Kinetic.group("Inputs");
        // Loop timing
        Kinetic.loop();
        // Status, log, notify, marks, battery
        Kinetic.status("text");
        Kinetic.status("info", "text");
        Kinetic.info("src", "msg");
        Kinetic.warn("src", "msg");
        Kinetic.error("src", "msg");
        Kinetic.notify("warn", "title", "body");
        Kinetic.mark("label");
        Kinetic.battery(12.5);
        // Field frame, robot extents
        Kinetic.setFieldFrame("pedro");
        Kinetic.setRobotExtents(9.0, 9.0, 9.0, 9.0);
        // Inputs (and the pose topic Field/Truth uses)
        Kinetic.inputs("Inputs/Odometry", new Object());
        Class<KineticInput> input = KineticInput.class;
        Kinetic.pose("Field/Truth", 72.0, 72.0, 0.0, "pedro");
        // Tunables, live-tuning lock, change listener
        Class<KineticTunable> tunable = KineticTunable.class;
        Kinetic.tunables(Object.class);
        Kinetic.liveTuning(true);
        TunableListener l = (id, value) -> { };
        Kinetic.addTunableListener(l);
        // Gains
        KineticGains gains = new KineticGains().set(0, 0, 0, 0, 0, 0, 0).gravityAngleOffset(0.0);
        // Controls labels
        KineticControls c = Kinetic.controls("TeleOp").driver("RB", "Collect").hold().operator("LB", "Prev").press()
                .driver("LS", "Drive").axis().driver("RS", "Confirm").initOnly();
        // Game counts
        String held = KineticRoles.HELD_COUNT;
        String launch = KineticRoles.LAUNCH_COUNT;
        String score = KineticRoles.SCORE_COUNT;
        String element = KineticRoles.META_ELEMENT;
        String achievement = KineticRoles.META_ACHIEVEMENT;
        // Mechanism control (with the explicit-step update of row 63)
        KineticMechanismControl turret = new KineticMechanismControl("Turret", KineticMechanismControl.Type.TURRET);
        KineticMechanismControl.Type[] types = {KineticMechanismControl.Type.FLYWHEEL, KineticMechanismControl.Type.LIFT,
            KineticMechanismControl.Type.ROLLER};
        double out = turret.update(0.0, 0.0, 12.0, 0.02);
        out = turret.update(0.0, 0.0, 12.0);
        // Mechanism drawings
        KineticMechanismView view = Kinetic.mechanismView("Turret", 1.0, 1.0);
        // Pedro adapter
        KineticAdapters.pedro(new Object(), "Field/Pedro", "Path/Pedro");
        // Drive topics
        KineticDrive drive = Kinetic.drive("Drive").type(KineticDrive.Type.MECANUM);
        // Laptop gamepad
        boolean laptop = Kinetic.laptopGamepadActive(1);
        // Odometry display
        KineticOdometry odo = Kinetic.odometry("Odometry").inInches().radians().frame("pedro").pose(0, 0, 0);
        odo.send();
        // Pose estimator and its send()
        KineticPoseEstimator est = new KineticPoseEstimator("Fused").mode(KineticPoseEstimator.SHADOW).frame("pedro");
        est.addOdometry(0.0, 0.0, 0.0, 0L);
        est.send();
        // Vision page
        KineticVision vision = Kinetic.vision("Limelight");
        // Camera widget
        Kinetic.camera("Limelight", "http://limelight.local:5800");
        // Field drawing
        FieldDraw field = Kinetic.field("Field");
        Kinetic.path("Path/Planned", new double[] {0, 0, 1, 1}, "pedro");
        Kinetic.targetPose("Field/Target", 0.0, 0.0, 0.0, "pedro");
        // Project file and keep-outs
        KineticProject project = KineticProject.parse("{}");
        List<KineticKeepOut> keepOuts = project.activeKeepOuts("red", true);
        KineticKeepOut circle = KineticKeepOut.circle("id", "name", 0.0, 0.0, 1.0, 0.0);
        // Pathfinder, trajectory, collision
        KineticPathfinder.Result r = KineticPathfinder.find(0, 0, 0, 1, 1, 0, project, "red", true);
        KineticTrajectory traj = KineticTrajectoryGenerator.generate(r.path, project);
        List<KineticCollision.Issue> issues = KineticCollision.check(traj, "leg", project, "red");
        // Footprint check at run time (the robot block of the project)
        double[] poly = new double[8];
        KineticCollision.footprintInto(project.robot, 0.0, 0.0, 0.0, poly);
        // Frames
        double[] pt = new double[2];
        KineticFrames.toPedroInto("pedro", 144.0, 0.0, 0.0, pt, 0);
        double[] flipped = KineticFrames.flipPose("mirror", "pedro", 144.0, new double[] {0, 0, 0});
        // Path files
        KineticPath path = KineticPath.parse("{}");
        // Commands, named commands, and their clock
        KineticCommand cmd = KineticCommands.sequential(KineticCommands.waitSeconds(1.0), KineticCommands.none());
        KineticNamedCommands.register("name", cmd);
        KineticNamedCommands.clear();
        KineticClock clock = () -> 0.0;
        KineticCommands.setClock(clock);
        KineticCommands.setClock(null);
        double now = KineticCommands.nowS();
        // Route display
        RoutePlan route = Kinetic.route("Auto");
        Kinetic.routeStep("Auto", 0);
        // Competition mode
        Kinetic.competitionMode(true);
        boolean on = Kinetic.isCompetitionMode();
        // Robot POIs
        KineticRobot.Poi poi = KineticRobot.poi("exit");
        // Test guard for Queen Bee's own OpModes that move hardware outside a match
        KineticTestGuard guard = KineticTestGuard.drive(KineticTestGuard.Tier.STAND).maxPower(0.6).timeLimit(30.0)
                .exemptKeys(KineticTestGuard.DPAD);
        KineticTestGuard mechanismGuard = KineticTestGuard.mechanism(KineticTestGuard.Tier.STAND, 2000.0);
        boolean confirmed = guard.confirmed(null, null);
        boolean armed = guard.arm();
        boolean mustStop = guard.mustStop(null, null, 0.0, 0.0);
        double clamped = guard.clamp(0.4);
        guard.disarm();
        String why = guard.reason();
        // Kinetic test settings, applied by KineticSetup
        Kinetic.tuning.maxPower(1.0).requireHold(true);
        double cap = Kinetic.tuning.maxPower();
        boolean hold = Kinetic.tuning.requireHold();
        String capLine = Kinetic.tuning.outputCapLine();
        // Path trail compare roles
        String target = KineticRoles.TARGET_POSE;
        String error = KineticRoles.POSE_ERROR;
        String fused = KineticRoles.FUSED_POSE;
    }

    @Test
    public void roleStringsQueenBeeDependsOn() {
        assertEquals("heldCount", KineticRoles.HELD_COUNT);
        assertEquals("launchCount", KineticRoles.LAUNCH_COUNT);
        assertEquals("scoreCount", KineticRoles.SCORE_COUNT);
        assertEquals("fusedPose", KineticRoles.FUSED_POSE);
        assertEquals("targetPose", KineticRoles.TARGET_POSE);
        assertEquals("poseError", KineticRoles.POSE_ERROR);
    }
}
