package org.firstinspires.ftc.teamcode.queenbee.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.queenbee.config.Controls;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Turret;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Pads;
import org.firstinspires.ftc.teamcode.queenbee.kinetic.KineticBridge;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.AutoRoute;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.RouteCatalog;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.RoutePicker;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.RouteRunner;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.Step;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.EdgeButton;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.SnapshotPublisher;
import org.firstinspires.ftc.teamcode.queenbee.robot.QueenBee;

/**
 * Queen Bee AUTO with a Driver Station route picker (works with Kinetic's competition mode on). In INIT: D-pad up and down pick
 * the route, D-pad left and right pick RED or BLUE. Start configuration: the lift deck on its lower stop, and the turret
 * turned BY HAND against its ZERO (left) hard stop (decision 16; the INIT screen shows the pre-match checklist line). AUTO INIT
 * zeros both there with no motion (the turret zero is re-taken every INIT loop) and holds the hood and the FLOWER tool on their
 * stops (R103). Each INIT loop also runs the Limelight with the route's start pose as a zero check ("tags say X deg": ok,
 * check, or SUSPECT; a suspect zero blocks auto-fire), and, if an earlier OpMode in this app left a zero, shows where that zero
 * says the turret is (a warning when it is not on the stop). PLAY confirms the lift zero with a short stall; the turret makes no homing move (rule 20, hard stops only). The routes
 * are PLACEHOLDERS (see RouteCatalog).
 */
@Autonomous(name = "Queen Bee Auto", group = "0 Competition", preselectTeleOp = "Queen Bee TeleOp")
public class QueenBeeAuto extends OpMode {
    private QueenBee robot;
    private final RoutePicker picker = new RoutePicker(RouteCatalog.all());
    private final EdgeButton prev = new EdgeButton();
    private final EdgeButton next = new EdgeButton();
    private final EdgeButton red = new EdgeButton();
    private final EdgeButton blue = new EdgeButton();
    private RouteRunner runner;
    private KineticBridge kinetic;
    private SnapshotPublisher publisher;

    @Override
    public void init() {
        robot = new QueenBee(hardwareMap);
        kinetic = KineticBridge.create();
        kinetic.setup();
        publisher = new SnapshotPublisher(kinetic);
        robot.initAuto(picker.alliance(), BallType.POLLEN, BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        if (!robot.missingDevices().isEmpty()) {
            telemetry.addLine("Missing devices: " + robot.missingDevices());
        }
    }

    @Override
    public void init_loop() {
        kinetic.loop();
        double t = getRuntime();
        prev.update(Pads.down(gamepad1, Controls.MENU_PREVIOUS_ROUTE_BUTTON), t);
        next.update(Pads.down(gamepad1, Controls.MENU_NEXT_ROUTE_BUTTON), t);
        red.update(Pads.down(gamepad1, Controls.ALLIANCE_RED_BUTTON), t);
        blue.update(Pads.down(gamepad1, Controls.ALLIANCE_BLUE_BUTTON), t);
        picker.update(prev.pressed(), next.pressed(), red.pressed(), blue.pressed());
        AutoRoute r = picker.chosen();
        robot.alliance = picker.alliance();
        robot.holdHandZero();
        robot.initVisionCheck(t, r.startPose());
        telemetry.addLine("CHECK: " + Turret.PREMATCH_CHECK + " (zeroed there by hand, no motion)");
        telemetry.addData("Zero check", robot.zeroCheckLine());
        String carried = robot.carriedZeroWarning();
        if (!carried.isEmpty()) {
            telemetry.addLine("WARNING: " + carried);
        }
        telemetry.addData("Alliance", picker.alliance() + " (D-pad left RED, right BLUE)");
        telemetry.addData("Route", picker.line() + (r.placeholder() ? "  [PLACEHOLDER]" : ""));
        for (Step s : r.steps()) {
            telemetry.addLine("  " + s.describe());
        }
        if (kinetic.active()) {
            telemetry.addLine("Kinetic laptop link is on");
        }
        if (kinetic.versionMismatch()) {
            telemetry.addLine("Kinetic library " + kinetic.libraryVersion() + " is not the checked "
                    + KineticBridge.CHECKED_KINETIC_VERSION + ": recheck KineticBridge.");
        }
    }

    @Override
    public void start() {
        double t = getRuntime();
        AutoRoute r = picker.chosen();
        robot.alliance = picker.alliance();  // QueenBee.stop() carries it into TeleOp
        if (r.startPose() != null) {
            robot.setStartPose(r.startPose());
        }
        robot.start(t);
        runner = new RouteRunner(r, robot);
    }

    @Override
    public void loop() {
        kinetic.loop();  // first line: Kinetic's loop-time topics cover the whole pass
        double t = getRuntime();
        if (robot.periodOver(t)) {
            runner.stop();
        } else {
            runner.update(t);
        }
        robot.update(t);
        publisher.publish(robot.snapshot(t, runner.stepIndex()));
        telemetry.addData("Step", runner.stepIndex() < 0 ? "done" : runner.route().step(runner.stepIndex()).describe());
        if (!runner.note().isEmpty()) {
            telemetry.addData("Note", runner.note());
        }
        telemetry.addData("Held", robot.counter.held() + " (limit " + robot.counter.limitCount() + ")");
        telemetry.addData("Fire", robot.fireBlock().text);
        telemetry.addData("FLOWER", robot.flower.state());
    }

    @Override
    public void stop() {
        if (runner != null) {
            runner.stop();
        }
        robot.stop();
    }
}
