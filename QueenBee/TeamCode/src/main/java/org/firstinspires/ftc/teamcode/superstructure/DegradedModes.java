package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * Which goals each missing or faulted device blocks (ARCHITECTURE.md 7.1, 7.2, and 10.4 "Missing or faulted device";
 * AUTO-PLANNER.md 5 {@code degradedMask}). One bit per IO group of {@link Inputs} (the 16 IOs), set when the device is
 * missing at INIT, disconnected now, or switched off by its {@code DISABLE_} pit switch; the Expansion Hub bit is
 * {@link EhLossGuard}'s EH_LOST. {@link #allowed} answers per goal from the fixed {@link #blocks} table:
 * <ul>
 *   <li>A FATAL health finding (no drive motors, no Pinpoint at INIT) is the drive-only safe mode: only IDLE.</li>
 *   <li>EH lost: every goal that runs an EH motor (COLLECT, SCORE, FLOWER, the four reverse holds).</li>
 *   <li>Turret, shooter, or hood off: SCORE (no turret shot without a zero, no wheel, no hood); the shooter also blocks
 *       the B hold.</li>
 *   <li>Intake or indexer: COLLECT, FLOWER, and their reverse holds; the indexer also blocks SCORE (no feed).</li>
 *   <li>Lift, shovel, or the front wall sensor: FLOWER (CI-1 needs the lift known down; the deploy gate needs the
 *       front range).</li>
 *   <li>Odometry lost at runtime: the pose-driven goals PARK and FLOWER (the dock); intake, feed, turret, hood, and
 *       wheel keep running (7.2 "Pinpoint lost at runtime").</li>
 *   <li>IMU, Limelight, webcam, LED, gamepad, match: no goal is blocked here (their consumers degrade on their own:
 *       the fire gate's tilt and fix terms, the TeleOp LT hold standing for the webcam, G17).</li>
 * </ul>
 * IDLE, HOLD, MANUAL, and CHECK are never blocked except by a FATAL; inside MANUAL each mechanism's own refusal still
 * applies. Pure, allocation-free.
 */
public final class DegradedModes {
    /** The 16 IO groups (the order of {@link Inputs}, the timing, tuning, and worker records excluded). */
    public enum Device {
        HUB, DRIVE, ODOMETRY, IMU, TURRET, SHOOTER, LIFT, INDEXER, INTAKE, SHOVEL, WALLS, LIMELIGHT, WEBCAM, LED,
        GAMEPAD, MATCH
    }

    /** The pit switches that mark a device off (the hood shares the shooter IO, so it has its own bit). */
    public static final int PIT_HOOD = 1 << 16;

    private static final Device[] DEVICES = Device.values();
    private static final Goal[] GOALS = Goal.values();

    private static int g(Goal... goals) {
        int m = 0;
        for (Goal x : goals) {
            m |= 1 << x.ordinal();
        }
        return m;
    }

    /** Goals each device blocks (bit = goal ordinal), by {@link Device} ordinal. */
    private static final int[] BLOCKS = new int[DEVICES.length];
    /** Goals the hood pit switch blocks. */
    private static final int HOOD_BLOCKS = g(Goal.SCORE);

    static {
        BLOCKS[Device.HUB.ordinal()] = g(Goal.COLLECT, Goal.SCORE, Goal.FLOWER, Goal.EJECT_INDEXER, Goal.EJECT_FLYWHEEL,
                Goal.EJECT_ROLLER, Goal.GENTLE_REVERSE);
        BLOCKS[Device.DRIVE.ordinal()] = g(Goal.PARK, Goal.FLOWER);
        BLOCKS[Device.ODOMETRY.ordinal()] = g(Goal.PARK, Goal.FLOWER);
        BLOCKS[Device.TURRET.ordinal()] = g(Goal.SCORE);
        BLOCKS[Device.SHOOTER.ordinal()] = g(Goal.SCORE, Goal.EJECT_FLYWHEEL);
        BLOCKS[Device.LIFT.ordinal()] = g(Goal.FLOWER);
        BLOCKS[Device.INDEXER.ordinal()] = g(Goal.COLLECT, Goal.SCORE, Goal.FLOWER, Goal.EJECT_INDEXER);
        BLOCKS[Device.INTAKE.ordinal()] = g(Goal.COLLECT, Goal.FLOWER, Goal.EJECT_ROLLER, Goal.GENTLE_REVERSE);
        BLOCKS[Device.SHOVEL.ordinal()] = g(Goal.FLOWER);
        BLOCKS[Device.WALLS.ordinal()] = g(Goal.FLOWER);
    }

    /** The goals a device blocks (bit = goal ordinal). */
    public static int blocks(Device d) {
        return BLOCKS[d.ordinal()];
    }

    private static final String[] NAMES = {
            "Pit.DISABLE_LIFT", "Pit.DISABLE_SHOVEL", "Pit.DISABLE_INTAKE", "Pit.DISABLE_INDEXER", "Pit.DISABLE_SHOOTER",
            "Pit.DISABLE_TURRET", "Pit.DISABLE_HOOD", "Pit.DISABLE_WEBCAM"};

    /** The pit switches this loop (from the view). */
    public boolean disableLift;
    public boolean disableShovel;
    public boolean disableIntake;
    public boolean disableIndexer;
    public boolean disableShooter;
    public boolean disableTurret;
    public boolean disableHood;
    public boolean disableWebcam;

    private int[] slots;
    private int mask;
    private int initMask;
    private boolean fatal;
    private int blocked;

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        disableLift = Superstructure.readBool(v, slots[0], disableLift);
        disableShovel = Superstructure.readBool(v, slots[1], disableShovel);
        disableIntake = Superstructure.readBool(v, slots[2], disableIntake);
        disableIndexer = Superstructure.readBool(v, slots[3], disableIndexer);
        disableShooter = Superstructure.readBool(v, slots[4], disableShooter);
        disableTurret = Superstructure.readBool(v, slots[5], disableTurret);
        disableHood = Superstructure.readBool(v, slots[6], disableHood);
        disableWebcam = Superstructure.readBool(v, slots[7], disableWebcam);
    }

    /** Devices missing at INIT (from {@code HealthReport}): they stay off for the OpMode. */
    public void setInitMissing(Device d, boolean missing) {
        int bit = 1 << d.ordinal();
        initMask = missing ? initMask | bit : initMask & ~bit;
    }

    /** A FATAL health finding: the drive-only safe mode (only IDLE). */
    public void setFatal(boolean f) {
        fatal = f;
    }

    /** This loop's device states. */
    public void update(Inputs in, boolean ehLost) {
        int m = initMask;
        m |= bit(Device.HUB, ehLost);
        m |= bit(Device.DRIVE, !in.drive.connected);
        m |= bit(Device.ODOMETRY, !in.odometry.connected);
        m |= bit(Device.IMU, !in.imu.connected);
        m |= bit(Device.TURRET, !in.turret.connected || disableTurret);
        m |= bit(Device.SHOOTER, !in.shooter.connected || disableShooter);
        m |= bit(Device.LIFT, !in.lift.connected || disableLift);
        m |= bit(Device.INDEXER, !in.indexer.connected || disableIndexer);
        m |= bit(Device.INTAKE, !in.intake.connected || disableIntake);
        m |= bit(Device.SHOVEL, !in.shovel.connected || disableShovel);
        m |= bit(Device.WALLS, !in.walls.connected[WallSensorInputs.FRONT]);
        m |= bit(Device.LIMELIGHT, !in.limelight.connected);
        m |= bit(Device.WEBCAM, !in.webcam.connected || disableWebcam);
        m |= bit(Device.LED, !in.led.connected);
        m |= bit(Device.GAMEPAD, !in.gamepad.connected[0]);
        mask = m;
        int b = disableHood ? HOOD_BLOCKS : 0;
        for (int i = 0; i < DEVICES.length; i++) {
            if ((m & (1 << i)) != 0) {
                b |= BLOCKS[i];
            }
        }
        blocked = b;
    }

    private static int bit(Device d, boolean on) {
        return on ? 1 << d.ordinal() : 0;
    }

    /** True when {@code goal} may run with this loop's devices. */
    public boolean allowed(Goal goal) {
        if (goal == null) {
            return false;
        }
        if (fatal) {
            return goal == Goal.IDLE;
        }
        return (blocked & (1 << goal.ordinal())) == 0;
    }

    /** The refusal for a blocked goal ({@link Refusal#NONE} when allowed). */
    public Refusal why(Goal goal) {
        if (allowed(goal)) {
            return Refusal.NONE;
        }
        if (fatal) {
            return Refusal.DEVICE_MISSING;
        }
        if ((mask & (1 << Device.HUB.ordinal())) != 0 && (BLOCKS[Device.HUB.ordinal()] & (1 << goal.ordinal())) != 0) {
            return Refusal.EH_LOST;
        }
        return pitBlocks(goal) ? Refusal.PIT_DISABLED : Refusal.DEVICE_MISSING;
    }

    private boolean pitBlocks(Goal goal) {
        int b = disableHood ? HOOD_BLOCKS : 0;
        b |= disableLift ? BLOCKS[Device.LIFT.ordinal()] : 0;
        b |= disableShovel ? BLOCKS[Device.SHOVEL.ordinal()] : 0;
        b |= disableIntake ? BLOCKS[Device.INTAKE.ordinal()] : 0;
        b |= disableIndexer ? BLOCKS[Device.INDEXER.ordinal()] : 0;
        b |= disableShooter ? BLOCKS[Device.SHOOTER.ordinal()] : 0;
        b |= disableTurret ? BLOCKS[Device.TURRET.ordinal()] : 0;
        return (b & (1 << goal.ordinal())) != 0;
    }

    /** True when {@code d} is missing, faulted, or switched off this loop. */
    public boolean off(Device d) {
        return (mask & (1 << d.ordinal())) != 0;
    }

    /** The device mask (bit = {@link Device} ordinal) for AUTO's task menu. */
    public int mask() {
        return mask;
    }

    public boolean fatal() {
        return fatal;
    }

    /** Goals allowed this loop (bit = goal ordinal). */
    public int allowedMask() {
        int m = 0;
        for (Goal x : GOALS) {
            if (allowed(x)) {
                m |= 1 << x.ordinal();
            }
        }
        return m;
    }
}
