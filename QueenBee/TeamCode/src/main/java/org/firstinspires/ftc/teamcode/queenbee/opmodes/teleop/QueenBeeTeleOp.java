package org.firstinspires.ftc.teamcode.queenbee.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.queenbee.config.Button;
import org.firstinspires.ftc.teamcode.queenbee.config.Controls;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Driving;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Shooter;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Turret;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Pads;
import org.firstinspires.ftc.teamcode.queenbee.kinetic.KineticBridge;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.EdgeButton;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.Mode;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.ModeSelector;
import org.firstinspires.ftc.teamcode.queenbee.logic.drive.MecanumMath;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.queenbee.logic.lift.LiftLogic;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.SnapshotPublisher;
import org.firstinspires.ftc.teamcode.queenbee.robot.QueenBee;

/**
 * Queen Bee competition TeleOp (gamepad 1; gamepad 2 may use the "either" controls). Controls from proposal/controls.json, which
 * keeps the team 38063 layout: left stick drive (field-centric), right stick x turn, LB slow, RB intake (stops at 4), RT fire
 * (one button: each ball fires when every check passes), LT the mode's assist, Y/B/A/X jam and reverse controls, View heading,
 * Menu field/robot-centric, D-pad up hand shoot, D-pad down park (PLACEHOLDER), D-pad left/right POLLEN/NECTAR mode, left stick
 * press FLOWER mode, right stick press MANUAL.
 * <p>
 * TELEOP INIT commands no servo (R103). Everything stops at 0:00 (G404). The turret zero is carried from AUTO; if TeleOp starts
 * without one (on its own, or after an app restart), INIT zeros the turret where it sits and shows a high-priority warning with
 * the pre-match checklist line (decision 16: turn it by hand onto the ZERO stop), and auto-fire stays blocked until a stall
 * re-home or a Limelight fix confirms the zero. The turret never homes by itself; MANUAL, hold D-pad left 1 s re-homes it by a stall (the fallback).
 * The stick drive is slew-limited to the TeleOp acceleration and braking cap (decision 11, DriveAccel).
 */
@TeleOp(name = "Queen Bee TeleOp", group = "0 Competition")
public class QueenBeeTeleOp extends OpMode {
    private QueenBee robot;
    private final ModeSelector modes = new ModeSelector();
    private final EdgeButton pollenPress = new EdgeButton();
    private final EdgeButton nectarPress = new EdgeButton();
    private final EdgeButton flowerPress = new EdgeButton();
    private final EdgeButton manualPress = new EdgeButton();
    private final EdgeButton driveModePress = new EdgeButton();
    private final EdgeButton headingHold = new EdgeButton();
    private final EdgeButton rangeUp = new EdgeButton();
    private final EdgeButton rangeDown = new EdgeButton();
    private final EdgeButton liftPress = new EdgeButton();
    private final EdgeButton allianceRed = new EdgeButton();
    private final EdgeButton allianceBlue = new EdgeButton();
    private final EdgeButton countUp = new EdgeButton();
    private final EdgeButton countDown = new EdgeButton();
    private final EdgeButton parkPress = new EdgeButton();
    private final EdgeButton overridePress = new EdgeButton();
    private boolean liftRehomeFired;
    private boolean turretRehomeFired;
    private KineticBridge kinetic;
    private SnapshotPublisher publisher;
    private boolean fieldCentric = Driving.FIELD_CENTRIC_START;
    private double headingOffset;
    private double purgeHeldSinceSec = Double.NaN;
    private Alliance alliance = Alliance.RED;

    private double now() {
        return getRuntime();
    }

    @Override
    public void init() {
        robot = new QueenBee(hardwareMap);
        robot.initTeleop();
        alliance = robot.alliance;
        kinetic = KineticBridge.create();
        kinetic.setup();
        publisher = new SnapshotPublisher(kinetic);
        telemetry.addLine("Queen Bee TeleOp: INIT moves nothing (R103).");
        if (!robot.missingDevices().isEmpty()) {
            telemetry.addLine("Missing devices: " + robot.missingDevices());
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
    public void init_loop() {
        kinetic.loop();
        double t = now();
        // Ball count: from AUTO if it handed over; otherwise 4 unknown (G407 safe side) until the driver counts by eye.
        if (!robot.countFromAuto()) {
            countUp.update(Pads.down(gamepad1, Controls.COUNT_UP_BUTTON), t);
            countDown.update(Pads.down(gamepad1, Controls.COUNT_DOWN_BUTTON), t);
            int n = robot.counter.held();
            if (countUp.pressed()) {
                robot.reseedCountByDriver(n + 1);
            } else if (countDown.pressed()) {
                robot.reseedCountByDriver(n - 1);
            }
            telemetry.addData("Balls in robot", robot.counter.held()
                    + "  (no AUTO count: check by eye; D-pad up and down change it)");
        } else {
            telemetry.addData("Balls in robot", robot.counter.held() + " (" + robot.counter.mix() + ", from AUTO)");
        }
        allianceRed.update(Pads.down(gamepad1, Controls.ALLIANCE_RED_BUTTON), t);
        allianceBlue.update(Pads.down(gamepad1, Controls.ALLIANCE_BLUE_BUTTON), t);
        if (allianceRed.pressed()) {
            alliance = Alliance.RED;
        }
        if (allianceBlue.pressed()) {
            alliance = Alliance.BLUE;
        }
        double[] c = alliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        gamepad1.setLedColor(c[0], c[1], c[2], -1);
        telemetry.addData("Alliance", alliance + " (D-pad left RED, right BLUE)");
        robot.alliance = alliance;
        if (!robot.turretZeroCarried()) {
            robot.holdHandZero();
            robot.initVisionCheck(t, null);
            telemetry.addLine("!! NO TURRET ZERO FROM AUTO: auto-fire is blocked until a re-home or a Limelight fix");
            telemetry.addLine("CHECK: " + Turret.PREMATCH_CHECK + " (zeroed there by hand, no motion)");
            telemetry.addData("Zero check", robot.zeroCheckLine());
            String carried = robot.carriedZeroWarning();
            if (!carried.isEmpty()) {
                telemetry.addLine("WARNING: " + carried);
            }
        }
    }

    @Override
    public void start() {
        robot.alliance = alliance;
        robot.start(now());
    }

    @Override
    public void loop() {
        kinetic.loop();  // first line: Kinetic's loop-time topics cover the whole pass
        double t = now();
        // ---- mode (press edges) ----
        pollenPress.update(Pads.down(gamepad1, Controls.POLLEN_MODE_BUTTON), t);
        nectarPress.update(Pads.down(gamepad1, Controls.NECTAR_MODE_BUTTON), t);
        flowerPress.update(Pads.down(gamepad1, Controls.FLOWER_MODE_BUTTON), t);
        manualPress.update(Pads.down(gamepad1, Controls.MANUAL_MODE_BUTTON), t);
        modes.update(pollenPress.pressed(), nectarPress.pressed(), flowerPress.pressed(), manualPress.pressed());
        Mode mode = modes.mode();
        if (modes.takeChanged()) {
            if (mode.blips == 0) {
                gamepad1.rumble(Controls.RUMBLE_LONG_MS);
            } else {
                gamepad1.rumbleBlips(mode.blips);
            }
        }
        robot.mode = mode;

        // ---- drive ----
        driveModePress.update(Pads.down(gamepad1, Controls.DRIVE_MODE_BUTTON), t);
        if (driveModePress.pressed()) {
            fieldCentric = !fieldCentric;
        }
        headingHold.update(Pads.down(gamepad1, Controls.HEADING_RESET_BUTTON), t);
        if (headingHold.heldFor(t) >= Driving.HEADING_RESET_HOLD_SEC) {
            headingOffset = robot.drive.pose().heading;
        }
        double sx = -gamepad1.left_stick_y;
        double sy = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        double scale = Pads.down(gamepad1, Controls.SLOW_MODE_BUTTON) ? Driving.SLOW_MODE_SCALE : 1.0;
        double[] rc = fieldCentric
                ? MecanumMath.fieldToRobot(sx, sy, robot.drive.pose().heading - headingOffset)
                : new double[]{sx, sy};
        robot.stopDrive();
        robot.driveForward = rc[0] * scale;
        robot.driveLeft = rc[1] * scale;
        robot.driveTurn = turn * scale;

        // ---- intake and jams (either gamepad) ----
        robot.intakeWanted = Pads.either(gamepad1, gamepad2, Controls.INTAKE_BUTTON);
        robot.reverseFast = Pads.either(gamepad1, gamepad2, Controls.REVERSE_INTAKE_BUTTON);
        robot.reverseGentle = Pads.either(gamepad1, gamepad2, Controls.GENTLE_REVERSE_BUTTON);
        boolean y = Pads.either(gamepad1, gamepad2, Controls.UNJAM_INDEXER_BUTTON);
        boolean b = Pads.either(gamepad1, gamepad2, Controls.UNJAM_SHOOTER_BUTTON);
        // Purge check (open decision): Y and B together for 1 s.
        if (y && b) {
            if (Double.isNaN(purgeHeldSinceSec)) {
                purgeHeldSinceSec = t;
            } else if (t - purgeHeldSinceSec >= Controls.PURGE_HOLD_SEC) {
                robot.tryPurge(t);
                purgeHeldSinceSec = Double.POSITIVE_INFINITY;
            }
            robot.unjamIndexer = false;
            robot.unjamShooter = false;
        } else {
            purgeHeldSinceSec = Double.NaN;
            robot.unjamIndexer = y;
            robot.unjamShooter = b;
        }

        // ---- fire (Y or B beat shooting) ----
        boolean jamHeld = y || b;
        boolean rt = Pads.down(gamepad1, Controls.FIRE_BUTTON)
                || (mode == Mode.MANUAL && Pads.down(gamepad2, Controls.FIRE_BUTTON));
        boolean hand = mode != Mode.MANUAL && Pads.either(gamepad1, gamepad2, Controls.HAND_SHOOT_BUTTON);
        robot.fireHeld = !jamHeld && (rt || hand);
        robot.manualAim = mode == Mode.MANUAL || hand;

        // ---- MANUAL D-pad: range steps, reset, lift ----
        rangeUp.update(Pads.either(gamepad1, gamepad2, Controls.HAND_SHOOT_BUTTON), t);
        rangeDown.update(Pads.either(gamepad1, gamepad2, Controls.PARK_BUTTON), t);
        parkPress.update(Pads.either(gamepad1, gamepad2, Controls.PARK_BUTTON), t);
        liftPress.update(Pads.down(gamepad1, Controls.NECTAR_MODE_BUTTON), t);
        robot.liftRequest = LiftLogic.Request.NONE;
        if (!liftPress.down()) {
            liftRehomeFired = false;
        }
        if (!pollenPress.down()) {
            turretRehomeFired = false;
        }
        if (mode == Mode.MANUAL) {
            if (rangeUp.pressed()) {
                robot.manualRangeIn += Shooter.MANUAL_RANGE_STEP_IN;
            }
            if (rangeDown.pressed()) {
                robot.manualRangeIn -= Shooter.MANUAL_RANGE_STEP_IN;
            }
            if (pollenPress.pressed()) {
                robot.manualRangeIn = Shooter.MANUAL_RANGE_IN;
            }
            if (liftPress.pressed()) {
                robot.liftRequest = robot.liftLogic.raised() || robot.liftLogic.targetMm() > 0
                        ? LiftLogic.Request.LOWER_FORCED : LiftLogic.Request.RAISE;
            }
            // Holds fire once per hold (a held button must not restart the homing every loop).
            if (liftPress.heldFor(t) >= Controls.LIFT_REHOME_HOLD_SEC && !liftRehomeFired) {
                robot.rehomeLift(t);
                liftRehomeFired = true;
            }
            if (pollenPress.heldFor(t) >= Controls.TURRET_REHOME_HOLD_SEC && !turretRehomeFired) {
                robot.rehomeTurret(t);
                turretRehomeFired = true;
            }
        } else {
            // Automatic lift (controls.json): rise while RT is held and the robot is still; lower on a hard stick push or a
            // hard brake (shed check), and before PARK (driver command). While the webcam is not healthy the sheds cannot be
            // checked, so the lift does not rise by itself (raise it in MANUAL); a lower then goes ahead with a warning.
            double stick = Math.hypot(sx, sy);
            double speed = robot.drive.speedMps();
            boolean hardBrake = stick < QueenBeeConstants.Lift.BRAKE_STICK && speed > QueenBeeConstants.Lift.BRAKE_SPEED_MPS;
            if (parkPress.pressed()) {
                robot.liftRequest = LiftLogic.Request.LOWER_FORCED;
            } else if (rt && speed < QueenBeeConstants.Drive.STILL_SPEED_MPS && robot.vision.webcamHealthy()) {
                robot.liftRequest = LiftLogic.Request.RAISE;
            } else if (stick > QueenBeeConstants.Lift.LOWER_ON_STICK || hardBrake) {
                robot.liftRequest = LiftLogic.Request.LOWER;
            }
        }

        // ---- fire-permit override (a proposal: only with Vision.TELEOP_OVERRIDE_ALLOWED; gamepad 2) ----
        overridePress.update(Pads.down(gamepad2, Controls.VISION_OVERRIDE_BUTTON), t);
        if (overridePress.pressed() && QueenBeeConstants.Vision.TELEOP_OVERRIDE_ALLOWED) {
            robot.visionOverride = !robot.visionOverride;
        }

        // ---- LT: the mode's assist ----
        boolean lt = Pads.down(gamepad1, Controls.ASSIST_BUTTON);
        robot.flowerRun = lt && (mode == Mode.FLOWER || mode == Mode.MANUAL);
        robot.flowerManual = mode == Mode.MANUAL;
        if (lt && (mode == Mode.POLLEN || mode == Mode.NECTAR)) {
            // PLACEHOLDER: corner routine (POLLEN) and LOADING ZONE assist (NECTAR). For now LT runs the intake.
            robot.intakeWanted = true;
        }
        // PLACEHOLDER: D-pad down park assist (drive to the LOADING ZONE) is not written yet.

        robot.update(t);

        publisher.publish(robot.snapshot(t, -1));
        telemetry.addData("Mode", mode + (fieldCentric ? "  field-centric" : "  robot-centric"));
        telemetry.addData("Held", robot.counter.held() + " (limit " + robot.counter.limitCount() + ", "
                + robot.counter.mix() + (robot.counter.suspect() ? ", suspect" : "") + ")");
        telemetry.addData("Fire", robot.fireBlock().text);
        telemetry.addData("Intake", robot.intakeLogic.state() + ", visor " + robot.intakeLogic.visor());
        telemetry.addData("Indexer", robot.indexerLogic.state());
        telemetry.addData("FLOWER", robot.flower.state() + (robot.flower.reason().isEmpty() ? "" : ": " + robot.flower.reason()));
        telemetry.addData("Flywheel", String.format("%.0f rpm", robot.flywheelRpm()));
        telemetry.addData("Turret", robot.turretHomeState()
                + (robot.turretFault().isEmpty() ? "" : ": " + robot.turretFault())
                + (robot.turretStalled() ? "  (stalled, power cut: MANUAL, hold D-pad left 1 s)" : "")
                + (robot.limelight.zeroSuspect() ? "  (zero suspect: re-home)" : "")
                + (robot.zeroUnverified() ? "  (zero not checked)" : ""));
        double fixAge = robot.limelight.fixAgeSec(t);
        telemetry.addData("Limelight", (Double.isInfinite(fixAge) ? "no fix (" + robot.limelight.reject() + ")"
                : String.format(java.util.Locale.US, "fix %.1f s ago, trim %.1f deg", fixAge, robot.limelight.aimTrimDeg()))
                + (robot.visionOverride && QueenBeeConstants.Vision.TELEOP_OVERRIDE_ALLOWED ? "  OVERRIDE ON" : ""));
        telemetry.addData("Lift", String.format("%.0f mm, home %s", robot.liftLogic.positionMm(), robot.liftHomeState())
                + (robot.liftLogic.faultReason().isEmpty() ? "" : ": " + robot.liftLogic.faultReason())
                + (robot.liftLogic.loweredBlind() ? "  (lowered without a shed check: webcam off)" : "")
                + (robot.vision.webcamHealthy() ? "" : "  (auto raise off: webcam off)"));
        if (!robot.purgeReason().isEmpty()) {
            telemetry.addData("Purge", "failed: " + robot.purgeReason());
        }
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
