package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * Which goals a missing, disconnected, or switched-off device blocks. A FATAL allows only IDLE; otherwise IDLE, HOLD,
 * MANUAL, and CHECK are never blocked (MANUAL's own interlocks still apply).
 */
public final class DegradedModes {
    /** The IO groups of {@link Inputs}. */
    public enum Device {
        HUB, DRIVE, ODOMETRY, IMU, TURRET, SHOOTER, LIFT, INDEXER, INTAKE, SHOVEL, WALLS, LIMELIGHT, WEBCAM, LED,
        GAMEPAD, MATCH
    }

    private static final Device[] DEVICES = Device.values();

    private static int g(Goal... goals) {
        int m = 0;
        for (Goal x : goals) {
            m |= 1 << x.ordinal();
        }
        return m;
    }

    /** Goals each device blocks (bit = goal ordinal). */
    private static final int[] BLOCKS = new int[DEVICES.length];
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
            "Pit.DISABLE_LIFT", "Pit.DISABLE_SHOVEL", "Pit.DISABLE_INTAKE", "Pit.DISABLE_INDEXER",
            "Pit.DISABLE_SHOOTER", "Pit.DISABLE_TURRET", "Pit.DISABLE_HOOD", "Pit.DISABLE_WEBCAM"};

    public boolean disableLift;
    public boolean disableShovel;
    public boolean disableIntake;
    public boolean disableIndexer;
    public boolean disableShooter;
    public boolean disableTurret;
    public boolean disableHood;
    public boolean disableWebcam;

    private final Tunables tunables = new Tunables(NAMES);
    private int mask;
    private int initMask;
    private boolean fatal;
    private int blocked;

    public void fill(TuningView v) {
        if (!tunables.use(v)) {
            return;
        }
        disableLift = tunables.getBoolean(0, disableLift);
        disableShovel = tunables.getBoolean(1, disableShovel);
        disableIntake = tunables.getBoolean(2, disableIntake);
        disableIndexer = tunables.getBoolean(3, disableIndexer);
        disableShooter = tunables.getBoolean(4, disableShooter);
        disableTurret = tunables.getBoolean(5, disableTurret);
        disableHood = tunables.getBoolean(6, disableHood);
        disableWebcam = tunables.getBoolean(7, disableWebcam);
    }

    /** A device missing at INIT stays off for the OpMode. */
    public void setInitMissing(Device d, boolean missing) {
        int bit = 1 << d.ordinal();
        initMask = missing ? initMask | bit : initMask & ~bit;
    }

    /** The drive-only safe mode. */
    public void setFatal(boolean f) {
        fatal = f;
    }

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

    public boolean allowed(Goal goal) {
        if (goal == null) {
            return false;
        }
        if (fatal) {
            return goal == Goal.IDLE;
        }
        return (blocked & (1 << goal.ordinal())) == 0;
    }

    /** The refusal for a blocked goal; NONE when allowed. */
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

    public boolean off(Device d) {
        return (mask & (1 << d.ordinal())) != 0;
    }

    public int mask() {
        return mask;
    }

    public boolean fatal() {
        return fatal;
    }
}
