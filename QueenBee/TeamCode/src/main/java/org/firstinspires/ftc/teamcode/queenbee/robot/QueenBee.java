package org.firstinspires.ftc.teamcode.queenbee.robot;

import java.util.List;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Count;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Flower;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Shooter;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Turret;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.AutoActions;
import org.firstinspires.ftc.teamcode.queenbee.logic.auto.IntakeSource;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.LedPattern;
import org.firstinspires.ftc.teamcode.queenbee.logic.control.Mode;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Anchor;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Vision;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Wall;
import org.firstinspires.ftc.teamcode.queenbee.logic.drive.AccelLimiter;
import org.firstinspires.ftc.teamcode.queenbee.logic.drive.GoToPose;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.ContactAnchors;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.FieldPoints;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.PoseDrift;
import org.firstinspires.ftc.teamcode.queenbee.logic.field.WallRanging;
import org.firstinspires.ftc.teamcode.queenbee.logic.flower.FlowerTool;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.BallCounter;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.IndexerLogic;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.PassMeter;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.PurgeCheck;
import org.firstinspires.ftc.teamcode.queenbee.logic.intake.IntakeLogic;
import org.firstinspires.ftc.teamcode.queenbee.logic.intake.VisorHeight;
import org.firstinspires.ftc.teamcode.queenbee.logic.lift.LiftLogic;
import org.firstinspires.ftc.teamcode.queenbee.logic.sensing.ColorClassifier;
import org.firstinspires.ftc.teamcode.queenbee.logic.sensing.HysteresisEdge;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.AimSolver;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.DipDetector;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.FireControl;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.FlywheelController;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.FlywheelSpeed;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.ShotSelector;
import org.firstinspires.ftc.teamcode.queenbee.logic.shooter.ShotTable;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.RobotSnapshot;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.Topics;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretController;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretHoming;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretStallWatch;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretWrap;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretZero;
import org.firstinspires.ftc.teamcode.queenbee.logic.vision.LimelightTracker;
import org.firstinspires.ftc.teamcode.queenbee.logic.vision.PoseHistory;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.FlowerToolSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.LedSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.LiftSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.queenbee.subsystems.WallSensorSubsystem;

/**
 * The whole robot: subsystems (hardware) wired to the pure logic (state machines). The OpModes set the per-loop commands
 * (public fields below), then call {@link #update(double)} once per loop. It also implements {@link AutoActions} for the route
 * runner.
 * <p>
 * Rules kept here: R103 (TELEOP INIT commands no servo: {@link #outputsEnabled} stays false until PLAY), G403 and G404 (nothing
 * moves after the period ends), G407 (every intake and FLOWER decision uses limitCount), G410 (FLOWER lock at 1:00).
 */
public final class QueenBee implements AutoActions {
    /**
     * Zeros, pose, alliance, and the ball count carried from one OpMode's STOP into the next INIT (same process, static). The
     * turret offset is carried when it came from the hard stop (the hand zero or a stall re-home); the lift zero is checked against
     * the encoder in TeleOp INIT.
     */
    static final class Carry {
        static boolean liftZeroed;
        static double liftZeroTicks;
        static boolean turretZeroed;
        static double turretOffsetDeg;
        static Pose2 pose;
        static Alliance alliance = Alliance.RED;
        /** The count at AUTO STOP (the AUTO-to-TeleOp handoff); null if none. Used once by TeleOp INIT. */
        static BallCounter.Snapshot count;
        static long countSavedNanos;
    }

    // ---- hardware ----
    private final Devices devices;
    private final List<LynxModule> hubs;
    private final HardwareMap map;
    public final DriveSubsystem drive;
    public final IntakeSubsystem intake;
    public final IndexerSubsystem indexer;
    public final LiftSubsystem lift;
    public final TurretSubsystem turret;
    public final ShooterSubsystem shooter;
    public final FlowerToolSubsystem flowerHw;
    public final VisionSubsystem vision;
    public final WallSensorSubsystem walls;
    public final LedSubsystem led;

    // ---- logic ----
    public final BallCounter counter = new BallCounter();
    public final IntakeLogic intakeLogic = new IntakeLogic(counter);
    public final IndexerLogic indexerLogic = new IndexerLogic(counter);
    public final FlowerTool flower = new FlowerTool(counter);
    public final LiftLogic liftLogic = new LiftLogic();
    public final TurretZero turretZero = new TurretZero();
    private final TurretHoming turretHoming = new TurretHoming();
    private final TurretStallWatch turretStallWatch = new TurretStallWatch();
    private final AccelLimiter accel = new AccelLimiter();
    private final PoseHistory poseHistory = new PoseHistory();
    public final LimelightTracker limelight = new LimelightTracker();
    private final WallRanging wallRanging = new WallRanging();
    private final ContactAnchors contactAnchors = new ContactAnchors();
    public final PoseDrift drift = new PoseDrift();
    private final TurretController turretController = new TurretController();
    private final FlywheelSpeed flywheelSpeed = new FlywheelSpeed(Shooter.TICKS_PER_REV, Shooter.SPEED_WINDOW_SEC);
    private final FlywheelController flywheel = new FlywheelController();
    private final DipDetector dip = new DipDetector();
    private final HysteresisEdge s1Edge = new HysteresisEdge(Count.S1_ON_MM, Count.S1_OFF_MM, Count.S1_DEBOUNCE_SEC);
    private final HysteresisEdge s2Edge = new HysteresisEdge(0.5, 0.5, 0.0);
    /** S3 left-pocket entries (GARDEN early count). */
    private final HysteresisEdge s3PocketEdge = new HysteresisEdge(Count.S3_POCKET_ON_MM, Count.S3_POCKET_OFF_MM,
            Count.S1_DEBOUNCE_SEC);
    private final PassMeter passMeter = new PassMeter();
    private final PurgeCheck purge = new PurgeCheck();

    // ---- per-loop commands (set by the OpMode before update) ----
    public Alliance alliance = Alliance.RED;
    public Mode mode = Mode.POLLEN;
    public boolean isAuto;
    /** Robot-frame drive command (forward, left, turn ccw), used when {@link #driveTarget} is null. */
    public double driveForward, driveLeft, driveTurn;
    public boolean intakeWanted;
    public boolean reverseFast;
    public boolean reverseGentle;
    public boolean fireHeld;
    /** MANUAL or hand shoot: turret locked forward, range from {@link #manualRangeIn}. */
    public boolean manualAim;
    public double manualRangeIn = Shooter.MANUAL_RANGE_IN;
    public boolean flowerRun;
    public boolean flowerManual;
    public LiftLogic.Request liftRequest = LiftLogic.Request.NONE;
    public boolean unjamIndexer;
    public boolean unjamShooter;
    /**
     * Which up CELL to aim at (RED frame). Starts true; swapped by the AUTO shot-count tip model ({@link #onTipByShotCount}) and by
     * the Limelight when {@code Vision.HIVE_FLIP_FRAMES} frames in a row show the other HIVE state.
     */
    public boolean audienceSideUp = true;
    /**
     * TeleOp: the driver's fire-permit override (lets aimed shots fire without a recent Limelight fix). Has no effect unless
     * {@code Vision.TELEOP_OVERRIDE_ALLOWED} (a proposal that needs the user's OK).
     */
    public boolean visionOverride;
    /** False in TELEOP INIT (R103): no servo or motor is commanded. */
    public boolean outputsEnabled;

    // ---- state ----
    private Pose2 driveTarget;
    private double driveMaxPower = 0.6;
    private Pose2 flowerSeat;
    private Pose2 seatAnchor;
    private double matchStartSec = Double.NaN;
    private int shots;
    private double lastShotSec = -99.0;
    private double lastPickupSec = -99.0;
    private double lastRejectSec = -99.0;
    /** Last loop's applied indexer and roller powers (what moved a ball over S1 this loop). */
    private double lastIndexerPower;
    private double lastRollerPower;
    private boolean countFromAuto;
    private IntakeSource intakeSource;
    private double aimTrimAppliedDeg;
    private double lastTagPoseSec = Double.NEGATIVE_INFINITY;
    /** Last loop's applied robot-frame drive command (forward, left): the contact re-anchors look for a push into a wall. */
    private double lastDriveFwd;
    private double lastDriveLeft;
    private boolean turretZeroCarried;
    private FireControl.Block fireBlock = FireControl.Block.NOT_REQUESTED;
    private AimSolver.Aim aim;
    private ShotTable.Shot shot;
    private double turretTargetDeg;
    private boolean turretFlipping;
    private double batteryVolts = 12.0;
    private double flywheelRpm;
    private IndexerLogic.State lastIndexerState = IndexerLogic.State.IDLE;
    /** The turret offset before a driver re-home, to compare with what the stall finds; NaN if none. */
    private double turretPreRehomeOffsetDeg = Double.NaN;
    /** How far the driver's stall re-home found the stop from the hand (or carried) zero (deg); 0 if not measured. */
    private double turretRehomeErrorDeg;
    /**
     * TeleOp hand-zeroed in INIT because no zero was carried (an app restart between AUTO and TeleOp leaves the turret wherever
     * AUTO left it): auto-fire is blocked until a stall re-home or a Limelight fix confirms the zero.
     */
    private boolean zeroUnverified;
    /** The AUTO start pose (for the proposed preload exemption), null in TeleOp. */
    private Pose2 autoStartPose;
    /** Fire is held until this time after a tip (the CELL swings and settles; "not mid-tip"). */
    private double midTipUntilSec = Double.NEGATIVE_INFINITY;
    private double lastLimelightFlipSec = Double.NEGATIVE_INFINITY;
    private double lastNowSec;
    /** Chassis acceleration estimate (m/s^2) from the Pinpoint velocity, for the tag pose gate. */
    private double accelMps2;
    private double lastVx = Double.NaN;
    private double lastVy;
    private double lastVelSec;

    public QueenBee(HardwareMap hardwareMap) {
        map = hardwareMap;
        devices = new Devices(hardwareMap);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) {
            h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        drive = new DriveSubsystem(devices);
        intake = new IntakeSubsystem(devices);
        indexer = new IndexerSubsystem(devices);
        lift = new LiftSubsystem(devices);
        turret = new TurretSubsystem(devices, drive.frontLeft());
        shooter = new ShooterSubsystem(devices);
        flowerHw = new FlowerToolSubsystem(devices);
        vision = new VisionSubsystem(devices);
        walls = new WallSensorSubsystem(devices);
        led = new LedSubsystem(devices);
    }

    /** Devices the configuration lacks (each disables its subsystem). */
    public List<String> missingDevices() {
        return devices.missing();
    }

    // ================= INIT =================

    /**
     * AUTO INIT (R103: holds only, no motion): the start configuration rests the lift deck on its lower stop, so the lift encoder
     * is zeroed there provisionally and PLAY confirms it with a short stall. The turret (decision 16: no potentiometer, no homing
     * move) has been turned by hand against its LEFT stop before the match ({@link Turret#PREMATCH_CHECK}); its encoder is zeroed
     * there with no motion, and that zero is trusted (rule 20: hard stops only, no switches). Also seeds the pre-loads and holds
     * the hood on its 80 deg stop and the FLOWER tool on its stow stop. The FLOWER line probe is not written.
     */
    public void initAuto(Alliance a, BallType... preloads) {
        isAuto = true;
        alliance = a;
        Carry.alliance = a;
        clearCache();
        liftLogic.zeroHere(lift.ticks());
        turretZero.setByHandAtStop(turret.rawDeg(), Turret.HOME_STOP_DEG);
        turretZeroCarried = false;
        zeroUnverified = false;
        resetTracking();
        counter.seed(preloads);
        shooter.setHoodDeg(QueenBeeConstants.Hood.STOW_DEG);
        flowerHw.setSwingDeg(Flower.STOW_DEG);
        flowerHw.setBolt(FlowerTool.Bolt.POST_UP);
        vision.start();
    }

    /**
     * TELEOP INIT: commands no servo (R103). Takes the zeros, pose, and alliance from the last OpMode in this process. The turret
     * offset is carried if the last OpMode had one; otherwise (TeleOp started on its own) the turret is zeroed by hand on its left
     * stop like AUTO INIT (the checklist line asks for it). The lift zero is used only if the encoder still reads the deck on its
     * lower stop (an Expansion Hub encoder reset or a raised lift fails that, and PLAY re-homes). The ball
     * count comes from the AUTO-to-TeleOp handoff if AUTO stopped less than {@link Count#HANDOFF_MAX_SEC} ago; otherwise
     * (sensors.md F36) {@code held = 4}, types UNKNOWN, suspect, until shots or a passed purge check bring it down, or the
     * driver re-seeds it in INIT ({@link #reseedCountByDriver}).
     */
    public void initTeleop() {
        isAuto = false;
        alliance = Carry.alliance;
        clearCache();
        if (Carry.liftZeroed) {
            liftLogic.acceptCarriedZero(Carry.liftZeroTicks, lift.ticks());
        }
        if (Carry.turretZeroed) {
            turretZero.carry(Carry.turretOffsetDeg);
            turretZeroCarried = true;
            zeroUnverified = false;
        } else {
            // No zero from AUTO (TeleOp started on its own, or the app restarted after AUTO): the turret may not be on its stop.
            turretZero.setByHandAtStop(turret.rawDeg(), Turret.HOME_STOP_DEG);
            turretZeroCarried = false;
            zeroUnverified = true;
        }
        resetTracking();
        if (Carry.pose != null) {
            drive.setPose(Carry.pose);
        }
        BallCounter.Snapshot c = Carry.count;
        Carry.count = null;  // the handoff is used once
        if (c != null && (System.nanoTime() - Carry.countSavedNanos) / 1e9 <= Count.HANDOFF_MAX_SEC) {
            counter.restore(c);
            countFromAuto = true;
        } else {
            counter.seedUnknownFull();
            countFromAuto = false;
        }
        vision.start();
    }

    /** True if TeleOp INIT took the count from AUTO; false if it started at 4 unknown (or the driver re-seeded it). */
    public boolean countFromAuto() {
        return countFromAuto;
    }

    /** TeleOp INIT only: the driver counted the balls in the robot by eye (0 to 4). Types UNKNOWN, suspect set. */
    public void reseedCountByDriver(int n) {
        counter.seedByDriver(n);
        countFromAuto = false;
    }

    /**
     * INIT loop (no motion, R103): re-takes the hand zero on the left stop each INIT loop, so a turret nudged during INIT is
     * still zeroed where it sits at PLAY. Skipped when TeleOp carried the zero from AUTO.
     */
    public void holdHandZero() {
        if (turretZeroCarried || turretHoming.busy()) {
            return;
        }
        clearCache();
        turretZero.setByHandAtStop(turret.rawDeg(), Turret.HOME_STOP_DEG);
    }

    /**
     * INIT loop zero check (no motion): runs the Limelight tracker with the robot at {@code assumedPose} (the route's start pose
     * in AUTO; the carried pose in TeleOp) and the hand-zeroed turret, so the INIT screen can show what the tags say about the
     * zero ({@link #zeroCheckLine}). A suspect zero stays latched into PLAY and blocks auto-fire.
     */
    public void initVisionCheck(double nowSec, Pose2 assumedPose) {
        long loopStart = System.nanoTime();
        clearCache();
        drive.read();
        vision.read(loopStart);
        Pose2 p = assumedPose != null ? assumedPose : drive.pose();
        if (turretZero.zeroedAtStop() && !turretHoming.busy()) {
            poseHistory.add(nowSec, p, turretZero.angle(turret.rawDeg()), liftMmForCamera());
            limelight.update(vision.frame(), nowSec, alliance, audienceSideUp, poseHistory, Double.NEGATIVE_INFINITY);
            if (limelight.fixWithin(nowSec, Double.POSITIVE_INFINITY)) {
                zeroUnverified = false;
            }
        }
    }

    /** One INIT line: what the Limelight says about the turret zero. */
    public String zeroCheckLine() {
        if (limelight.zeroSuspect()) {
            return String.format(java.util.Locale.US,
                    "SUSPECT: tags say the turret is %.1f deg off. Put it on its ZERO stop (fire is blocked)",
                    limelight.zeroSuspectDeg());
        }
        double e = limelight.lastErrorDeg();
        if (Double.isNaN(e)) {
            return "no tags yet (" + limelight.reject() + ")";
        }
        return String.format(java.util.Locale.US, "%s: tags say %.1f deg", Math.abs(e) <= Vision.ZERO_CHECK_OK_DEG ? "ok"
                : "check", e);
    }

    /**
     * The turret angle (deg) by the zero carried from an earlier OpMode in this app process, NaN if none. If the turret is on its
     * ZERO stop this reads about {@code Turret.HOME_STOP_DEG}; the INIT screen warns otherwise ({@link #carriedZeroWarning}).
     */
    public double carriedZeroAngleDeg() {
        return Carry.turretZeroed ? turret.rawDeg() + Carry.turretOffsetDeg : Double.NaN;
    }

    /** An INIT warning when the carried zero says the turret is not on its stop ("" if none or fine). */
    public String carriedZeroWarning() {
        double a = carriedZeroAngleDeg();
        if (Double.isNaN(a) || Math.abs(a - Turret.HOME_STOP_DEG) <= Turret.HOME_INIT_MISMATCH_DEG) {
            return "";
        }
        return String.format(java.util.Locale.US,
                "The last zero says the turret is at %.1f deg, not on its ZERO stop (%.0f): check it", a, Turret.HOME_STOP_DEG);
    }

    /** True while TeleOp's hand zero (no carried zero) has not been confirmed by a re-home or a Limelight fix. */
    public boolean zeroUnverified() {
        return zeroUnverified;
    }

    /** Clears the hub bulk caches so the next reads are fresh (diagnostic OpModes that do not call {@link #update}). */
    public void refreshHubs() {
        clearCache();
    }

    /** True if TeleOp INIT carried the turret zero from the last OpMode (no hand check needed). */
    public boolean turretZeroCarried() {
        return turretZeroCarried;
    }

    private void resetTracking() {
        poseHistory.clear();
        limelight.reset();
        turretStallWatch.reset();
        turretRehomeErrorDeg = 0.0;
        turretPreRehomeOffsetDeg = Double.NaN;
    }

    /**
     * PLAY: start the clock and home the lift against its lower stop (slow, safe; rule 20). AUTO always confirms the INIT lift
     * zero with a short stall; TeleOp homes the lift only if it has no trusted zero. The turret never homes by itself (decision
     * 16): its zero is the hand zero from INIT, and the driver's stall re-home ({@link #rehomeTurret}) is the fallback.
     */
    public void start(double nowSec) {
        matchStartSec = nowSec;
        outputsEnabled = true;
        if (isAuto || liftLogic.state() != LiftLogic.State.READY) {
            liftLogic.startHoming(nowSec);
        }
        autoStartPose = isAuto ? drive.pose() : null;
        accel.reset(0, 0, 0, drive.pose().heading, nowSec);
    }

    private void startTurretHoming(double nowSec) {
        turretZero.clear();
        turretController.reset();
        turretHoming.start(turret.rawDeg(), nowSec);
    }

    /** The driver's stall re-home set the zero at the stop: compare it with the zero it replaced (a turret not on the stop at INIT). */
    private void onTurretZeroed() {
        if (!Double.isNaN(turretPreRehomeOffsetDeg)) {
            turretRehomeErrorDeg = turretZero.offsetDeg() - turretPreRehomeOffsetDeg;
            turretPreRehomeOffsetDeg = Double.NaN;
        }
        limelight.reset();  // the trim and the zero check were measured against the old zero
        zeroUnverified = false;
    }

    /** The turret may track and fire: zeroed at its hard stop (by hand, by a stall, or carried) and not homing. */
    public boolean turretReady() {
        return turretZero.zeroedAtStop() && !turretHoming.busy() && !turretHoming.faulted();
    }

    /**
     * STOP: everything off. Carries the pose, the alliance (as picked at PLAY), the turret offset (from the hand zero or a stall
     * re-home) and the lift zero, and, after AUTO, the ball count to the next OpMode.
     */
    public void stop() {
        Carry.pose = drive.pose();
        Carry.alliance = alliance;
        Carry.turretZeroed = false;
        Carry.liftZeroed = false;
        if (turretZero.zeroedAtStop()) {
            Carry.turretZeroed = true;
            Carry.turretOffsetDeg = turretZero.offsetDeg();
        }
        if (liftLogic.state() == LiftLogic.State.READY) {
            Carry.liftZeroed = true;
            Carry.liftZeroTicks = liftLogic.zeroTicks();
        }
        if (isAuto) {
            Carry.count = counter.snapshot();
            Carry.countSavedNanos = System.nanoTime();
        }
        drive.stop();
        intake.setRoller(0);
        indexer.setPower(0);
        lift.setPower(0);
        turret.setPower(0);
        shooter.setPower(0);
        vision.stop();
    }

    public void setStartPose(Pose2 p) {
        drive.setPose(p);
    }

    private void clearCache() {
        for (LynxModule h : hubs) {
            h.clearBulkCache();
        }
    }

    /** Seconds left in the match (AUTO counts the TeleOp period too, so G410 never locks in AUTO). */
    public double matchTimeLeft(double nowSec) {
        if (Double.isNaN(matchStartSec)) {
            return isAuto ? QueenBeeConstants.Match.AUTO_SEC + QueenBeeConstants.Match.TELEOP_SEC
                    : QueenBeeConstants.Match.TELEOP_SEC;
        }
        double length = isAuto ? QueenBeeConstants.Match.AUTO_SEC : QueenBeeConstants.Match.TELEOP_SEC;
        double left = Math.max(0.0, length - (nowSec - matchStartSec));
        return isAuto ? left + QueenBeeConstants.Match.TELEOP_SEC : left;
    }

    /** True once this period is over: nothing may move (G403, G404). */
    public boolean periodOver(double nowSec) {
        if (Double.isNaN(matchStartSec)) {
            return false;
        }
        double length = isAuto ? QueenBeeConstants.Match.AUTO_SEC : QueenBeeConstants.Match.TELEOP_SEC;
        return nowSec - matchStartSec >= length;
    }

    // ================= LOOP =================

    public void update(double nowSec) {
        long loopStartNanos = System.nanoTime();
        lastNowSec = nowSec;
        clearCache();
        readBattery();

        // ---- sensors ----
        drive.read();
        intake.readS1(nowSec);
        indexer.read();
        vision.read(loopStartNanos);
        updateAccel(nowSec);
        double s3 = flowerHw.s3Mm();
        trackPose(nowSec);
        s1Edge.update(intake.s1Mm(), nowSec);
        s2Edge.updateDigital(indexer.s2Staged(), nowSec);
        flywheelSpeed.add(nowSec, shooter.ticks());
        flywheelRpm = flywheelSpeed.rpm();
        double speedMps = drive.speedMps();

        // ---- count (S1) ----
        // What moved a ball over S1: last loop's applied powers. The roller pushing a ball in while the indexer is stopped (shot
        // window, jam alert) counts (a low count is the dangerous direction, G407); only a reverse makes a return token.
        BallCounter.Feed feed = BallCounter.feedFrom(lastIndexerPower, lastRollerPower);
        double idxTicks = indexer.ticks();
        boolean rejectNow = false;
        if (s1Edge.rose()) {
            BallType type = ColorClassifier.classify(intake.hue(), intake.saturation(), alliance);
            BallCounter.Entry e = counter.onS1Entry(type, feed, false, nowSec);
            if (e == BallCounter.Entry.REJECT) {
                rejectNow = true;
                lastRejectSec = nowSec;
            } else if (e == BallCounter.Entry.COUNTED || e == BallCounter.Entry.TOKEN_USED) {
                lastPickupSec = nowSec;
            }
            passMeter.onRise(idxTicks, type, e == BallCounter.Entry.COUNTED || e == BallCounter.Entry.TOKEN_USED
                    || e == BallCounter.Entry.RETURN_USED);
        }
        if (s1Edge.fell()) {
            if (feed == BallCounter.Feed.REVERSE) {
                counter.onS1FallDuringReverse();
            }
            if (passMeter.onFall(idxTicks)) {
                counter.onDoublePass();  // rule 4: two touching balls in one long pass
            }
        }
        if (s1Edge.on() && lastIndexerPower > 0.0 && s1Edge.heldFor(nowSec) >= Count.S1_REST_SEC) {
            counter.onS1Resting();
            passMeter.markUsed();  // rule 5: its falling edge never adds a count
        }
        // S3 early count of left-pocket entries, GARDEN only (concept-H.md 5).
        s3PocketEdge.update(s3, nowSec);
        if (s3PocketEdge.rose() && intakeSource == IntakeSource.GARDEN && intakeWanted && !flower.active()) {
            counter.onPocketEntry(nowSec);
        }
        counter.update(nowSec);

        // ---- FLOWER tool ----
        FlowerTool.Inputs fi = new FlowerTool.Inputs();
        fi.runHeld = flowerRun;
        fi.manual = flowerManual;
        fi.seatDistanceMm = seatDistanceMm();
        fi.robotSpeedMps = speedMps;
        fi.timeLeftSec = matchTimeLeft(nowSec);
        fi.swingDeg = flowerHw.swingDeg();
        fi.boltFbDeg = flowerHw.boltFbDeg();
        fi.visorClosed = intake.visorAt(VisorHeight.CLOSED, nowSec)
                || (s3 >= QueenBeeConstants.Visor.S3_CLOSED_MIN_MM && s3 <= QueenBeeConstants.Visor.S3_CLOSED_MAX_MM
                && !intake.hasVisorFeedback());
        fi.visorAtFlower = intake.visorAt(VisorHeight.FLOWER, nowSec);
        fi.s3Mm = s3;
        fi.webcamNectarAtFlower = vision.nectarAtFlower();
        fi.robotPushed = robotPushed();
        FlowerTool.State before = flower.state();
        flower.update(fi, nowSec);
        if (flower.state() == FlowerTool.State.SWING_OUT && before != FlowerTool.State.SWING_OUT) {
            seatAnchor = anchorAtFlowerSeat(s3);
        }
        if (!flower.holdPosition()) {
            seatAnchor = flower.state() == FlowerTool.State.STOWED ? null : seatAnchor;
        }

        // ---- intake ----
        IntakeLogic.Inputs ii = new IntakeLogic.Inputs();
        ii.wantIntake = intakeWanted;
        ii.reverseFast = reverseFast;
        ii.reverseGentle = reverseGentle;
        ii.rejectNow = rejectNow;
        ii.webcamOpponentNear = vision.webcamHealthy() && vision.opponentNearMouth();
        ii.overCurrent = intake.overCurrent();
        ii.rollerCurrentA = intakeLogic.state() == IntakeLogic.State.FULL_CLOSING ? intake.rollerCurrentA() : Double.NaN;
        ii.sinceLastPickupSec = nowSec - lastPickupSec;
        ii.s1Dead = intake.s1Dead();
        ii.flowerToolActive = flower.active();
        ii.flowerVisor = flower.visorRequest();
        ii.flowerRoller = flower.rollerOn();
        ii.purging = indexerLogic.purging();
        intakeLogic.update(ii, nowSec);

        // ---- aim and shot ----
        Pose2 pose = drive.pose();
        aim = AimSolver.solve(pose, FieldPoints.upCellAim(alliance, audienceSideUp));
        BallType head = counter.head() == null ? BallType.POLLEN : counter.head();
        double range = manualAim ? manualRangeIn : aim.rangeIn;
        shot = ShotSelector.select(head, liftLogic.raised(), range);

        // ---- turret ----
        // Hard-stop homing (rule 20): no switch; the zero comes from a stall on the stop ring (TurretHoming).
        if (turretHoming.busy()) {
            if (turretHoming.update(turret.rawDeg(), nowSec, turretZero)) {
                onTurretZeroed();
            }
            turretFlipping = true;
            if (!turretHoming.busy()) {
                turretController.reset();
            }
        }
        double turretDeg = turretZero.angle(turret.rawDeg());
        double turretPower;
        if (turretHoming.busy() || turretHoming.faulted()) {
            turretPower = turretHoming.power();  // 0 in FAULT
        } else if (turretReady()) {
            // The Limelight rides the turret (option B): its aim trim is the measured minus predicted tag bearing at capture
            // time (heading error plus turret zero error), added to the pose aim while the fix is recent.
            double bearing = manualAim ? 0.0 : aim.bearingDeg;
            aimTrimAppliedDeg = 0.0;
            if (!manualAim && Vision.USE_AIM_TRIM && limelight.trimApplies(nowSec, Vision.FIX_WINDOW_SEC, pose)) {
                aimTrimAppliedDeg = limelight.aimTrimDeg();
                bearing += aimTrimAppliedDeg;
            }
            double wanted = AimSolver.turretForBearing(bearing);
            double limit = fireHeld ? TurretWrap.softLimit() : TurretWrap.idleLimit();
            TurretWrap.Target t = TurretWrap.choose(wanted, turretDeg, limit);
            turretTargetDeg = t.angleDeg;
            turretFlipping = t.flipping;
            turretPower = mode == Mode.MANUAL && !manualAim ? 0.0 : turretController.power(turretTargetDeg, turretDeg, nowSec);
        } else {
            turretPower = 0.0;
        }
        if (turretReady() && outputsEnabled) {
            turretStallWatch.update(turretDeg, turretPower, nowSec);  // a wrong hand zero shows up as a stall
        }
        if (turretStallWatch.tripped()) {
            turretPower = 0.0;  // never keep driving into a stop: power stays cut until the driver re-homes
        }

        // ---- flywheel ----
        double target = 0.0;
        if (fireHeld) {
            target = shot.rpm;
        } else if (counter.held() > 0) {
            target = Shooter.IDLE_RPM;  // idle whenever a ball is held
        }
        if (liftLogic.sinceMove(nowSec) < QueenBeeConstants.Lift.SPINUP_STAGGER_SEC && flywheel.target() == 0.0) {
            target = 0.0;  // stagger the spin-up after a lift move (brownout)
        }
        flywheel.setTarget(target);
        flywheel.track(flywheelRpm, ShotSelector.readyBand(head), nowSec);

        // ---- fire permit ----
        FireControl.Inputs f = new FireControl.Inputs();
        f.fireHeld = fireHeld;
        f.manualAim = manualAim;
        f.s2Staged = indexer.s2Staged();
        f.gateBusy = indexerLogic.firing();
        f.jammed = indexerLogic.jammed();
        f.unconfirmed = counter.unconfirmed();
        f.head = head;
        f.inRange = shot.inRange;
        f.flywheelRpm = flywheelRpm;
        f.targetRpm = shot.rpm;
        f.inBandSec = flywheel.inBandFor(nowSec);
        f.sinceLastShotSec = nowSec - lastShotSec;
        f.lastShotNectar = indexerLogic.lastShotNectar();
        double hoodNow = shooter.hoodDeg();
        f.hoodErrorDeg = Double.isNaN(hoodNow) ? 0.0 : hoodNow - shot.hoodDeg;
        f.turretHomed = turretReady();
        f.turretFlipping = turretFlipping;
        f.turretErrorDeg = turretTargetDeg - turretDeg;
        f.turretStalled = turretStallWatch.tripped();
        f.zeroSuspect = limelight.zeroSuspect();
        f.zeroUnverified = zeroUnverified;
        f.visionFresh = FireControl.visionFix(Vision.REQUIRE_FIX_TO_FIRE, limelight.fixAgeSec(nowSec), Vision.FIX_WINDOW_SEC)
                || visionOverrideActive() || autoPreloadExempt(pose);
        f.hiveMidTip = nowSec < midTipUntilSec;  // the AUTO shot-count tip model
        f.liftAtTarget = liftLogic.atTarget();
        f.sinceLiftMoveSec = liftLogic.sinceMove(nowSec);
        f.robotSpeedMps = speedMps;
        fireBlock = FireControl.check(f);
        if (fireBlock == FireControl.Block.NONE) {
            indexerLogic.requestShot();
        }

        // ---- indexer and gate ----
        boolean dipEvent = dip.update(flywheelRpm);
        double manualIdx = unjamIndexer ? -Math.min(Math.abs(QueenBeeConstants.Indexer.UNJAM_POWER),
                org.firstinspires.ftc.teamcode.queenbee.config.Controls.UNJAM_MAX_POWER) : 0.0;
        indexerLogic.update(indexer.s2Staged(), s2Edge.fell(), dipEvent, intakeLogic.indexerRequest(), manualIdx, nowSec);
        if (indexerLogic.state() == IndexerLogic.State.GATE_OPEN && lastIndexerState != IndexerLogic.State.GATE_OPEN) {
            dip.arm(flywheelRpm, head.isNectar() ? Shooter.DIP_FRACTION_NECTAR : Shooter.DIP_FRACTION_POLLEN);
        }
        if (indexerLogic.shotCompleted()) {
            dip.disarm();
            shots += indexerLogic.lastShot().popped;
            if (indexerLogic.lastShot().popped > 0) {
                lastShotSec = nowSec;
            }
        }
        if (indexerLogic.purging()) {
            // Pass only with S1 off, no S2 edge, no flywheel event, and both currents near their no-load baselines.
            purge.sample(nowSec, s1Edge.rose() || s1Edge.on(), s2Edge.fell(), dipEvent, intake.rollerCurrentA(),
                    indexer.currentA());
        } else if (lastIndexerState == IndexerLogic.State.PURGE) {
            dip.disarm();
            indexerLogic.finishPurge(purge.passed(), nowSec);
        }
        lastIndexerState = indexerLogic.state();
        // Re-anchor rule 1 (upward only): P1 full and steady, gate closed, no over-current, held 0: held becomes 1.
        if (counter.held() == 0 && s2Edge.on() && s2Edge.heldFor(nowSec) >= Count.REANCHOR_SETTLE_SEC
                && !indexerLogic.gateOpen() && !indexerLogic.firing() && !indexerLogic.purging() && !indexer.overCurrent()) {
            counter.onStagedWithEmptyCount();
        }

        // ---- lift ----
        liftLogic.request(liftRequest, speedMps, vision.webcamHealthy(), vision.shedsClear(), nowSec);
        liftLogic.update(lift.ticks(), nowSec);

        // ---- outputs ----
        boolean over = periodOver(nowSec);
        if (!outputsEnabled || over) {
            if (over) {
                stopOutputs();
            }
            lastIndexerPower = 0.0;
            lastRollerPower = 0.0;
            lastDriveFwd = 0.0;
            lastDriveLeft = 0.0;
            accel.reset(0, 0, 0, pose.heading, nowSec);
            return;
        }
        lastIndexerPower = indexerLogic.indexerPower();
        lastRollerPower = intakeLogic.rollerPower();
        // Drive
        if (driveTarget != null) {
            double[] c = GoToPose.command(pose, driveTarget, driveMaxPower);
            drive.drive(c[0], c[1], c[2]);
            accel.reset(c[0], c[1], c[2], pose.heading, nowSec);
            lastDriveFwd = c[0];
            lastDriveLeft = c[1];
        } else if (flower.holdPosition()) {
            drive.stop();  // hold the seat (BRAKE; Pinpoint hold is a TODO)
            accel.reset(0, 0, 0, pose.heading, nowSec);
            lastDriveFwd = 0.0;
            lastDriveLeft = 0.0;
        } else {
            double scale = liftLogic.down() ? 1.0 : QueenBeeConstants.Drive.RAISED_DRIVE_SCALE;
            double fwd = driveForward * scale;
            double left = driveLeft * scale;
            double turn = driveTurn * scale;
            if (!isAuto) {
                // Decision 11: TeleOp acceleration and braking cap, 0.45 g lift down to 0.36 g lift up.
                double[] c = accel.limit(fwd, left, turn, liftFraction(), pose.heading, nowSec);
                fwd = c[0];
                left = c[1];
                turn = c[2];
            }
            drive.drive(fwd, left, turn);
            lastDriveFwd = fwd;
            lastDriveLeft = left;
        }
        // Intake and visor
        intake.setRoller(intakeLogic.rollerPower());
        intake.setVisor(intakeLogic.visor(), nowSec);
        // Indexer and gate
        indexer.setPower(indexerLogic.indexerPower());
        indexer.setGate(indexerLogic.gateOpen());
        // Turret
        turret.setPower(turretPower);
        // Shooter and hood
        if (unjamShooter) {
            shooter.setPower(-Math.min(Math.abs(Shooter.UNJAM_POWER),
                    org.firstinspires.ftc.teamcode.queenbee.config.Controls.UNJAM_MAX_POWER));
        } else {
            shooter.setPower(flywheel.power(flywheelRpm, batteryVolts));
        }
        shooter.setHoodDeg(fireHeld || counter.held() > 0 ? shot.hoodDeg : QueenBeeConstants.Hood.STOW_DEG);
        // Lift
        lift.setPower(liftLogic.power());
        // FLOWER tool
        flowerHw.setSwingDeg(flower.swingCommandDeg());
        flowerHw.setBolt(flower.bolt());
        // LED
        boolean notHomed = !turretReady() || liftLogic.state() != LiftLogic.State.READY;
        led.set(LedPattern.position(indexerLogic.jammed(), nowSec - lastRejectSec,
                counter.suspect() || notHomed, fireBlock == FireControl.Block.NONE
                        || (fireBlock == FireControl.Block.NOT_REQUESTED && indexer.s2Staged()), counter.limitCount(),
                nowSec));
    }

    /** Lift height as a fraction of its raised height for the acceleration cap (the higher of position and target; 1 if unknown). */
    private double liftFraction() {
        if (liftLogic.state() != LiftLogic.State.READY) {
            return 1.0;
        }
        double up = QueenBeeConstants.Lift.UP_MM;
        return up <= 0 ? 1.0 : Math.max(liftLogic.positionMm(), liftLogic.targetMm()) / up;
    }

    /** Lift height (mm) for the camera pose; NaN if the lift has no zero. */
    private double liftMmForCamera() {
        return liftLogic.state() == LiftLogic.State.READY || liftLogic.busy() ? liftLogic.positionMm() : Double.NaN;
    }

    /** The proposed TeleOp driver override of the fix requirement is on (only if the user approved it in Vision). */
    private boolean visionOverrideActive() {
        return !isAuto && Vision.TELEOP_OVERRIDE_ALLOWED && visionOverride;
    }

    /** The proposed AUTO preload exemption: no shot yet and still at the start pose (only if the user approved it in Vision). */
    private boolean autoPreloadExempt(Pose2 pose) {
        return isAuto && Vision.AUTO_PRELOAD_EXEMPT && shots == 0 && autoStartPose != null
                && pose.distanceTo(autoStartPose) <= Vision.AUTO_PRELOAD_EXEMPT_IN;
    }

    /** Chassis acceleration (m/s^2) from the change of the Pinpoint field velocity, lightly filtered. */
    private void updateAccel(double nowSec) {
        double vx = drive.vxIn();
        double vy = drive.vyIn();
        if (!Double.isNaN(lastVx) && nowSec - lastVelSec > 1e-3) {
            double a = Math.hypot(vx - lastVx, vy - lastVy) * 0.0254 / (nowSec - lastVelSec);
            accelMps2 = 0.5 * accelMps2 + 0.5 * a;
        }
        lastVx = vx;
        lastVy = vy;
        lastVelSec = nowSec;
    }

    /**
     * Pose tracking, once per loop after the sensors are read (decisions 14 and 15): the capture-time history, the Limelight
     * (aim trim, fix, HIVE state, and tag pose), the wall distance sensors, and the contact re-anchors. Each reference is recorded
     * in {@link #drift} as reference minus odometry; corrections go through {@link #correctPose} (software only, the Pinpoint is
     * never written in play).
     */
    private void trackPose(double nowSec) {
        double speed = drive.speedMps();
        double omega = drive.omega();
        boolean turretKnown = turretZero.zeroedAtStop() && !turretHoming.busy();
        if (turretKnown) {
            poseHistory.add(nowSec, drive.pose(), turretZero.angle(turret.rawDeg()), liftMmForCamera());
            double lastLiftMove = nowSec - liftLogic.sinceMove(nowSec);
            limelight.update(vision.frame(), nowSec, alliance, audienceSideUp, poseHistory, lastLiftMove);
            if (zeroUnverified && limelight.fixWithin(nowSec, Double.POSITIVE_INFINITY)) {
                zeroUnverified = false;  // a fix inside the zero-suspect limit confirms the hand zero
            }
        }
        if (limelight.takeHiveFlip()) {
            if (nowSec >= midTipUntilSec) {
                // The tags have shown the other HIVE state for several frames: a tip (ours, a partner's, or a missed model tip).
                audienceSideUp = !audienceSideUp;
                lastLimelightFlipSec = nowSec;
            }
            // During the tip model's swing window the old state is still in view: ignore it.
        }
        LimelightTracker.PoseFix fix = limelight.takePoseFix();
        if (fix != null) {
            drift.record(PoseDrift.Source.TAGS, fix.odometryAtCapture, fix.fitted);
            boolean calm = Math.abs(Math.toDegrees(omega)) <= Vision.TAG_POSE_MAX_TURN_DEG_PER_SEC
                    && accelMps2 <= Vision.TAG_POSE_MAX_ACCEL_MPS2;
            if (Vision.USE_TAG_POSE && calm && nowSec - lastTagPoseSec >= Vision.TAG_POSE_PERIOD_SEC) {
                lastTagPoseSec = nowSec;
                double g = Math.max(0.0, Math.min(1.0, Vision.TAG_POSE_GAIN));
                correctPose(g * (fix.fitted.x - fix.odometryAtCapture.x), g * (fix.fitted.y - fix.odometryAtCapture.y), 0.0);
            }
        }
        Pose2 pose = drive.pose();
        walls.read(WallRanging.armed(WallRanging.Face.FRONT, pose, speed, omega), nowSec);
        Pose2 w = wallRanging.update(walls.readingsMm(), pose, speed, omega, nowSec);
        if (w != null) {
            drift.record(PoseDrift.Source.WALL, pose, w);
            if (Wall.ENABLED) {
                correctPose(w.x - pose.x, w.y - pose.y, 0.0);
            }
        }
        pose = drive.pose();
        ContactAnchors.Result c = contactAnchors.update(pose, speed, omega, lastDriveFwd, lastDriveLeft, alliance, nowSec);
        if (c != null) {
            drift.record(PoseDrift.Source.CONTACT, pose, c.pose);
            correctPose(c.pose.x - pose.x, c.pose.y - pose.y, Angles.error(pose.heading, c.pose.heading));
        }
    }

    /**
     * Moves the field pose (and its history) by a correction (in, rad) without writing the Pinpoint (no integrated motion is
     * lost; heading changes only when {@code dHeading} is not 0). A large correction drops the Limelight aim trim.
     */
    private void correctPose(double dx, double dy, double dHeading) {
        drive.correct(dx, dy, dHeading);
        poseHistory.offset(dx, dy, dHeading);
        limelight.onPoseCorrected(Math.hypot(dx, dy));
    }

    /**
     * The FLOWER seat re-anchor (decision 15) at the seat-to-swing transition. There is no contact or stall evidence here, so only
     * the along-heading axis is corrected, from S3 ({@link ContactAnchors#flowerSeatAlongHeading}); the cross axis and the heading
     * are kept. Applied only if the odometry is already within {@link Anchor#WINDOW_IN} and {@link Anchor#HEADING_DEG} of the seat.
     * Returns the pose to hold at the seat.
     */
    private Pose2 anchorAtFlowerSeat(double s3Mm) {
        Pose2 p = drive.pose();
        if (!Anchor.ENABLED) {
            return p;
        }
        Pose2 seat = flowerSeat;
        if (seat == null) {
            Pose2 a = alliance.fromRed(FieldPoints.redRearFlowerSeat(), FieldPoints.SIZE_IN);
            Pose2 b = alliance.fromRed(FieldPoints.redWallFlowerSeat(), FieldPoints.SIZE_IN);
            seat = p.distanceTo(a) <= p.distanceTo(b) ? a : b;
        }
        Pose2 seatFixed = ContactAnchors.flowerSeat(seat, s3Mm);
        if (p.distanceTo(seatFixed) > Anchor.WINDOW_IN
                || Math.toDegrees(Angles.distance(p.heading, seatFixed.heading)) > Anchor.HEADING_DEG) {
            return p;
        }
        Pose2 fixed = ContactAnchors.flowerSeatAlongHeading(p, seat, s3Mm);
        drift.record(PoseDrift.Source.CONTACT, p, fixed);
        correctPose(fixed.x - p.x, fixed.y - p.y, 0.0);
        return drive.pose();
    }

    private void stopOutputs() {
        drive.stop();
        intake.setRoller(0);
        indexer.setPower(0);
        lift.setPower(0);
        turret.setPower(0);
        shooter.setPower(0);
    }

    private void readBattery() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : map.voltageSensor) {
            double x = s.getVoltage();
            if (x > 0) {
                v = Math.min(v, x);
            }
        }
        batteryVolts = Double.isInfinite(v) ? 12.0 : v;
    }

    /** Distance (mm) to the nearer own-side FLOWER seat, or to the AUTO step's seat. */
    private double seatDistanceMm() {
        Pose2 p = drive.pose();
        if (flowerSeat != null) {
            return p.distanceTo(flowerSeat) * 25.4;
        }
        Pose2 a = alliance.fromRed(FieldPoints.redRearFlowerSeat(), FieldPoints.SIZE_IN);
        Pose2 b = alliance.fromRed(FieldPoints.redWallFlowerSeat(), FieldPoints.SIZE_IN);
        return Math.min(p.distanceTo(a), p.distanceTo(b)) * 25.4;
    }

    /** Moved more than 3 mm or 0.5 deg from the seat pose during the loop. */
    private boolean robotPushed() {
        if (seatAnchor == null || !flower.holdPosition()) {
            return false;
        }
        Pose2 p = drive.pose();
        return p.distanceTo(seatAnchor) * 25.4 > Flower.PUSHED_MM
                || Math.toDegrees(Angles.distance(p.heading, seatAnchor.heading)) > Flower.PUSHED_DEG;
    }

    /** Starts the purge check (Y and B held 1 s): only with the turret on target and the flywheel at speed. */
    public boolean tryPurge(double nowSec) {
        boolean ok = fireBlock != FireControl.Block.TURRET && turretReady()
                && flywheel.inBand(flywheelRpm, Shooter.READY_BAND_NECTAR);
        if (ok && !indexerLogic.purging()) {
            purge.start(nowSec);
            dip.arm(flywheelRpm, Shooter.DIP_FRACTION_POLLEN);  // any dip or spike in the purge fails it
            indexerLogic.startPurge(nowSec);
        }
        return ok;
    }

    /** Re-home the lift against its lower stop (MANUAL: hold D-pad right 1 s). Also clears a lift FAULT if it succeeds. */
    public void rehomeLift(double nowSec) {
        liftLogic.startHoming(nowSec);
    }

    /**
     * The driver's fallback (decision 16): re-home the turret by a slow stall into its left hard stop (MANUAL: hold D-pad left
     * 1 s). Also clears a turret FAULT if it succeeds. The stop it finds is compared with the zero it replaces.
     */
    public void rehomeTurret(double nowSec) {
        turretPreRehomeOffsetDeg = turretZero.zeroedAtStop() ? turretZero.offsetDeg() : Double.NaN;
        turretStallWatch.reset();  // power was cut while tripped; the homing drives the turret again
        startTurretHoming(nowSec);
    }

    /** Turret homing: IDLE, HOMING, DONE, or FAULT ({@link Topics#homeState}). */
    public String turretHomeState() {
        return Topics.homeState(turretHoming.faulted(), turretHoming.busy(), turretZero.zeroedAtStop());
    }

    /** Why the turret homing failed ("" if it did not). */
    public String turretFault() {
        return turretHoming.faulted() ? turretHoming.faultReason() : "";
    }

    /** Lift homing: IDLE, HOMING, DONE, or FAULT. */
    public String liftHomeState() {
        return Topics.homeState(liftLogic.state() == LiftLogic.State.FAULT, liftLogic.busy(),
                liftLogic.state() == LiftLogic.State.READY);
    }

    /** How far the driver's stall re-home found the stop from the zero it replaced (deg). */
    public double turretRehomeErrorDeg() {
        return turretRehomeErrorDeg;
    }

    /** True if the turret stalled since the last re-home (a jam, or a wrong hand zero): its power is cut until a re-home. */
    public boolean turretStalled() {
        return turretStallWatch.tripped();
    }

    // ================= AutoActions =================

    @Override
    public Pose2 pose() {
        return drive.pose();
    }

    @Override
    public void driveTo(Pose2 target, double maxPower) {
        driveTarget = target;
        driveMaxPower = maxPower;
    }

    @Override
    public boolean driveArrived() {
        return driveTarget == null || GoToPose.arrived(drive.pose(), driveTarget);
    }

    @Override
    public void stopDrive() {
        driveTarget = null;
        driveForward = 0;
        driveLeft = 0;
        driveTurn = 0;
    }

    @Override
    public void setIntake(IntakeSource source, boolean on) {
        intakeWanted = on;
        intakeSource = on ? source : null;
    }

    @Override
    public void setFlowerRun(boolean run, Pose2 seat) {
        flowerRun = run;
        flowerSeat = seat;
    }

    @Override
    public boolean flowerStowed() {
        return flower.state() == FlowerTool.State.STOWED;
    }

    @Override
    public void setFire(boolean held) {
        fireHeld = held;
    }

    @Override
    public boolean firing() {
        return indexerLogic.firing();
    }

    @Override
    public void setLift(boolean up) {
        liftRequest = up ? LiftLogic.Request.RAISE : LiftLogic.Request.LOWER_FORCED;
    }

    @Override
    public boolean liftAtTarget() {
        return liftLogic.atTarget();
    }

    @Override
    public int held() {
        return counter.held();
    }

    @Override
    public int limitCount() {
        return counter.limitCount();
    }

    @Override
    public boolean gardenStartAllowed(int gardenLeft) {
        return counter.gardenStartAllowed(gardenLeft);
    }

    /** True if the Limelight saw the HIVE state change within the last {@code Vision.TIP_SETTLE_SEC} (a partner's tip). */
    @Override
    public boolean tipSeen() {
        return lastNowSec - lastLimelightFlipSec <= Vision.TIP_SETTLE_SEC;
    }

    @Override
    public void onTipByShotCount() {
        audienceSideUp = !audienceSideUp;
        midTipUntilSec = lastNowSec + Vision.TIP_SETTLE_SEC;
    }

    // ================= readouts =================

    public FireControl.Block fireBlock() {
        return fireBlock;
    }

    public double flywheelRpm() {
        return flywheelRpm;
    }

    public int shots() {
        return shots;
    }

    public double batteryVolts() {
        return batteryVolts;
    }

    /** Why the last purge check failed ("" if it passed or none ran). */
    public String purgeReason() {
        return purge.reason();
    }

    /** The Limelight aim trim applied this loop (deg; 0 without a recent fix). */
    public double aimTrimAppliedDeg() {
        return aimTrimAppliedDeg;
    }

    /** Fills the dashboard snapshot. */
    public RobotSnapshot snapshot(double nowSec, int autoStep) {
        RobotSnapshot s = new RobotSnapshot();
        Pose2 p = drive.pose();
        s.xIn = p.x;
        s.yIn = p.y;
        s.headingRad = p.heading;
        s.vxIn = drive.vxIn();
        s.vyIn = drive.vyIn();
        s.omega = drive.omega();
        s.tags = vision.tagsInView();
        s.mode = mode.name();
        s.held = counter.held();
        s.unconfirmed = counter.unconfirmed();
        s.limitCount = counter.limitCount();
        int[] tc = counter.typeCounts();
        // heldCount topics must add up to held for Kinetic's G407 card: UNKNOWN balls (fired with the POLLEN table) are
        // published with POLLEN, and also on their own topic.
        s.nectar = Math.min(tc[1], counter.held());
        s.pollen = Math.max(0, counter.held() - s.nectar);
        s.unknown = tc[2];
        s.mix = counter.mix();
        s.suspect = counter.suspect();
        s.hasPiece = counter.held() > 0 || indexer.s2Staged();
        s.shots = shots;
        s.intakeState = intakeLogic.state().name();
        s.visor = intakeLogic.visor().name();
        s.indexerState = indexerLogic.state().name();
        s.flowerState = flower.state().name();
        s.flowerReason = flower.reason();
        s.flowerPulls = flower.pulls();
        s.fireBlock = fireBlock.text;
        s.rangeIn = aim == null ? Double.NaN : aim.rangeIn;
        s.s1Mm = intake.s1Mm();
        s.s1Hue = intake.hue();
        s.s2Staged = indexer.s2Staged();
        s.s3Mm = flowerHw.s3Mm();
        s.wallFrontMm = walls.mm(WallRanging.Face.FRONT);
        s.wallLeftMm = walls.mm(WallRanging.Face.LEFT);
        s.wallRightMm = walls.mm(WallRanging.Face.RIGHT);
        s.wallRearMm = walls.mm(WallRanging.Face.REAR);
        double age = limelight.fixAgeSec(nowSec);
        s.fixAgeSec = Double.isInfinite(age) ? Double.NaN : age;
        s.aimTrimDeg = limelight.aimTrimDeg();
        s.visionReject = limelight.reject();
        s.driftWall = drift.line(PoseDrift.Source.WALL);
        s.driftTags = drift.line(PoseDrift.Source.TAGS);
        s.driftContact = drift.line(PoseDrift.Source.CONTACT);
        s.shooterTargetRpm = flywheel.target();
        s.shooterRpm = flywheelRpm;
        s.shooterAtSpeed = flywheel.inBand(flywheelRpm, flywheel.lastBand());
        s.turretTargetDeg = turretTargetDeg;
        s.turretDeg = turretZero.angle(turret.rawDeg());
        s.turretOnTarget = Math.abs(s.turretTargetDeg - s.turretDeg) <= Turret.AIM_TOLERANCE_DEG;
        s.turretHomed = turretReady();
        s.turretHomeState = turretHomeState();
        s.liftHomeState = liftHomeState();
        s.hoodTargetDeg = shooter.hoodCommandDeg();
        s.hoodDeg = Double.isNaN(shooter.hoodDeg()) ? shooter.hoodCommandDeg() : shooter.hoodDeg();
        s.liftTargetMm = liftLogic.targetMm();
        s.liftMm = liftLogic.positionMm();
        s.liftAtTarget = liftLogic.atTarget();
        s.swingTargetDeg = flower.swingCommandDeg();
        s.swingDeg = Double.isNaN(flowerHw.swingDeg()) ? flower.swingCommandDeg() : flowerHw.swingDeg();
        s.autoStep = autoStep;
        if (turretHoming.faulted()) {
            s.statusLevel = "error";
            s.statusText = turretHoming.faultReason() + ". MANUAL: hold D-pad left 1 s to re-home";
        } else if (liftLogic.state() == LiftLogic.State.FAULT) {
            s.statusLevel = "error";
            s.statusText = liftLogic.faultReason() + ". MANUAL: hold D-pad right 1 s to re-home";
        } else if (flower.faulted()) {
            s.statusLevel = "error";
            s.statusText = "FLOWER tool: " + flower.reason();
        } else if (indexerLogic.jammed()) {
            s.statusLevel = "warn";
            s.statusText = "Indexer jam" + (purge.reason().isEmpty() ? "" : " (purge failed: " + purge.reason() + ")");
        } else if (!missingDevices().isEmpty()) {
            s.statusLevel = "warn";
            s.statusText = missingDevices().size() + " devices missing";
        } else if (turretStallWatch.tripped()) {
            s.statusLevel = "error";
            s.statusText = String.format(java.util.Locale.US,
                    "Turret stalled at %.0f deg: power cut, fire blocked. MANUAL: hold D-pad left 1 s to re-home",
                    turretStallWatch.trippedAtDeg());
        } else if (limelight.zeroSuspect()) {
            s.statusLevel = "error";
            s.statusText = String.format(java.util.Locale.US,
                    "Turret zero suspect: tags say %.1f deg off, fire blocked. MANUAL: hold D-pad left 1 s to re-home",
                    limelight.zeroSuspectDeg());
        } else if (zeroUnverified) {
            s.statusLevel = "warn";
            s.statusText = "No turret zero from AUTO: fire blocked until a re-home (MANUAL, hold D-pad left 1 s) or a Limelight fix";
        } else if (Math.abs(turretRehomeErrorDeg) > Turret.HOME_INIT_MISMATCH_DEG) {
            s.statusLevel = "warn";
            s.statusText = String.format(java.util.Locale.US,
                    "Turret re-home found the stop %.1f deg from the old zero (now zeroed at the stop)", turretRehomeErrorDeg);
        } else if (limelight.hiveMismatch()) {
            s.statusLevel = "warn";
            s.statusText = "Limelight tags do not match the HIVE state: check which CELL is up";
        } else {
            s.statusLevel = "ok";
            s.statusText = "Mode " + mode.name();
        }
        return s;
    }
}
