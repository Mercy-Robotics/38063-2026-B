package org.firstinspires.ftc.teamcode.queenbee.opmodes.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.Port;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Turret;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.WallRanging;
import org.firstinspires.ftc.teamcode.queenbee.logic.vision.LimelightTracker;
import org.firstinspires.ftc.teamcode.queenbee.robot.QueenBee;

/**
 * First step toward the guided Robot Check: lists every configured device against the port plan and shows the raw sensor
 * readings live. Moves nothing.
 * <p>
 * Limelight page (eval bench tests 2, 5, and 9 in one pass): gamepad 1 X takes the hand zero where the turret sits (no motion;
 * put it on its ZERO stop first), D-pad left and right pick RED or BLUE. Every tag is listed with its raw and upright (tx, ty),
 * the pitch-corrected bearing, the measured elevation, the elevation each HIVE state predicts from the Pinpoint pose and the
 * turret angle, and its vote; the tracker's reject reason and zero check are shown below.
 */
@TeleOp(name = "Queen Bee Port Check", group = "1 Diagnostics")
public class QueenBeePortCheck extends OpMode {
    private QueenBee robot;
    private boolean xWas;

    @Override
    public void init() {
        robot = new QueenBee(hardwareMap);
        robot.vision.start();
    }

    @Override
    public void stop() {
        robot.vision.stop();
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        show();
    }

    private void show() {
        robot.refreshHubs();
        robot.drive.read();
        robot.intake.readS1(getRuntime());
        robot.indexer.read();
        telemetry.addLine("Missing: " + (robot.missingDevices().isEmpty() ? "none" : robot.missingDevices()));
        telemetry.addData("S1 color", "%.0f mm, hue %.0f, sat %.2f%s", robot.intake.s1Mm(), robot.intake.hue(),
                robot.intake.saturation(), robot.intake.s1Dead() ? " (dead)" : "");
        telemetry.addData("S2 beam", robot.indexer.s2Staged() ? "broken (ball at P1)" : "clear");
        telemetry.addData("S3 laser", "%.0f mm", robot.flowerHw.s3Mm());
        robot.walls.read(false, getRuntime());
        telemetry.addData("Wall sensors", "front %.0f, left %.0f, right %.0f, rear %.0f mm", robot.walls.frontNowMm(),
                robot.walls.mm(WallRanging.Face.LEFT), robot.walls.mm(WallRanging.Face.RIGHT),
                robot.walls.mm(WallRanging.Face.REAR));
        if (gamepad1.dpad_left) {
            robot.alliance = Alliance.RED;
        } else if (gamepad1.dpad_right) {
            robot.alliance = Alliance.BLUE;
        }
        if (gamepad1.x && !xWas) {
            robot.holdHandZero();  // no motion: the turret must already sit on its ZERO stop
        }
        xWas = gamepad1.x;
        robot.initVisionCheck(getRuntime(), null);  // reads the Limelight and runs the tracker (no motion)
        double turretDeg = robot.turretZero.homed() ? robot.turretZero.angle(robot.turret.rawDeg()) : 0.0;
        telemetry.addData("Limelight", "%d tags in view, %s (X: hand zero%s; D-pad: %s)", robot.vision.tagsInView(),
                robot.limelight.reject().isEmpty() ? "fix" : "no fix: " + robot.limelight.reject(),
                robot.turretZero.homed() ? ", zeroed" : ", NOT zeroed: predictions assume turret 0", robot.alliance);
        telemetry.addData("Zero check", robot.zeroCheckLine());
        for (String line : LimelightTracker.diagnose(robot.vision.tags(), robot.drive.pose(), turretDeg, 0.0, robot.alliance,
                robot.audienceSideUp)) {
            telemetry.addLine("  " + line);
        }
        telemetry.addData("Turret raw", "%.2f deg", robot.turret.rawDeg());
        telemetry.addData("Turret home", robot.turretHomeState() + (robot.turretZero.homed()
                ? String.format(" (zeroed: %.2f deg)", robot.turretZero.angle(robot.turret.rawDeg()))
                : " (no zero: " + Turret.PREMATCH_CHECK + " AUTO or TeleOp INIT zeros it there; Port Check moves nothing)"));
        telemetry.addData("Lift home", robot.liftHomeState());
        telemetry.addData("Visor feedback", "%.1f deg", robot.intake.visorFeedbackDeg());
        telemetry.addData("Hood", "%.1f deg", robot.shooter.hoodDeg());
        telemetry.addData("FLOWER swing", "%.2f deg, bolt %.1f", robot.flowerHw.swingDeg(), robot.flowerHw.boltFbDeg());
        telemetry.addData("Lift ticks", robot.lift.ticks());
        telemetry.addData("Pose", robot.drive.pose());
        telemetry.addLine("Port plan (label = config name):");
        for (Port p : HardwareNames.PORTS) {
            telemetry.addLine("  " + p.port() + ": " + (p.hasLead() ? p.label() : p.name + " (built in)"));
        }
    }
}
