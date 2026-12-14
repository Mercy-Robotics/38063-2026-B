package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning.Shooter;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The fire permit (concept-H.md 5 "Fire"; spec-system.md 6 "Fire permit"; sensors.md "Fire state machine"). The gate opens for one
 * ball only when every check passes; {@link #check} returns the first one that blocks, so the Driver Station can show why.
 * One-button fire: hold RT and each loop that {@link #check} returns {@link Block#NONE}, the robot asks the indexer for one shot.
 * NECTAR waits for flywheel recovery after each shot. Pure Java.
 */
@PortedFrom("skeleton:logic/shooter/FireControl.java")
public final class FireControl {
    /** Why the gate stays closed. NONE = fire. */
    public enum Block {
        NONE("ready"),
        NOT_REQUESTED("fire not held"),
        NO_BALL("no ball at P1 (S2)"),
        GATE_BUSY("gate cycle running"),
        JAM("indexer jam"),
        UNCONFIRMED("two shots unconfirmed: purge check"),
        OUT_OF_RANGE("out of shot range"),
        FLYWHEEL("flywheel not in band"),
        RECOVERY("flywheel recovering"),
        STEADY("flywheel not steady (1 unconfirmed)"),
        HOOD("hood not at angle"),
        TURRET_NOT_HOMED("turret not homed"),
        TURRET_STALLED("turret stalled: re-home (MANUAL, hold D-pad left 1 s)"),
        ZERO_SUSPECT("turret zero suspect (Limelight bearing error): re-home"),
        ZERO_UNVERIFIED("turret zero not checked: re-home, or let the Limelight see the up CELL"),
        TURRET_FLIPPING("turret flipping"),
        TURRET("turret not on target"),
        VISION("no recent Limelight fix"),
        MID_TIP("HIVE mid-tip"),
        LIFT("lift not at target"),
        SPINUP_STAGGER("lift just moved"),
        MOVING("robot too fast");

        public final String text;

        Block(String text) {
            this.text = text;
        }
    }

    /** One loop's inputs. Public fields so tests and the robot fill them directly. */
    public static final class Inputs {
        public boolean fireHeld;
        /** MANUAL or hand shoot: skip the turret, vision, and range checks (aim with the chassis). */
        public boolean manualAim;
        public boolean s2Staged;
        public boolean gateBusy;
        public boolean jammed;
        public int unconfirmed;
        public BallType head = BallType.UNKNOWN;
        public boolean inRange = true;
        public double flywheelRpm;
        public double targetRpm;
        /** Seconds the flywheel has been in the head ball's band. */
        public double inBandSec;
        /** Seconds since the last shot left (large if none). */
        public double sinceLastShotSec = 99.0;
        public boolean lastShotNectar;
        public double hoodErrorDeg;
        public boolean turretHomed = true;
        /** The in-play stall watch tripped (turret power is cut until a re-home). */
        public boolean turretStalled;
        /** The Limelight saw a bearing error above Vision.ZERO_SUSPECT_DEG. */
        public boolean zeroSuspect;
        /** TeleOp hand-zeroed without a carried zero and nothing has confirmed it yet (no re-home, no zero check). */
        public boolean zeroUnverified;
        public boolean turretFlipping;
        public double turretErrorDeg;
        /** A Limelight fix (own UP CELL tags) captured within Vision.FIX_WINDOW_SEC (decision 13), or the rule is off. */
        public boolean visionFresh = true;
        public boolean hiveMidTip;
        public boolean liftAtTarget = true;
        public double sinceLiftMoveSec = 99.0;
        public double robotSpeedMps;
    }

    private FireControl() {
    }

    /**
     * The vision input of the permit (decision 13: fire only with a recent Limelight fix): true when the rule is off
     * ({@code Vision.REQUIRE_FIX_TO_FIRE} false) or the latest fix was captured at most {@code windowSec} ago.
     */
    public static boolean visionFix(boolean required, double fixAgeSec, double windowSec) {
        return !required || (fixAgeSec >= 0.0 && fixAgeSec <= windowSec);
    }

    public static Block check(Inputs in) {
        if (!in.fireHeld) {
            return Block.NOT_REQUESTED;
        }
        if (in.jammed) {
            return Block.JAM;
        }
        if (in.gateBusy) {
            return Block.GATE_BUSY;
        }
        if (!in.s2Staged) {
            return Block.NO_BALL;
        }
        if (in.unconfirmed >= 2) {
            return Block.UNCONFIRMED;
        }
        if (!in.manualAim && !in.inRange) {
            return Block.OUT_OF_RANGE;
        }
        double band = ShotSelector.readyBand(in.head);
        if (in.targetRpm <= 0 || Math.abs(in.flywheelRpm - in.targetRpm) > band * in.targetRpm) {
            return Block.FLYWHEEL;
        }
        double recovery = in.lastShotNectar ? Shooter.NECTAR_RECOVERY_SEC : Shooter.POLLEN_RECOVERY_SEC;
        if (in.sinceLastShotSec < 99.0 && (in.sinceLastShotSec < recovery || in.inBandSec < recovery)) {
            return Block.RECOVERY;
        }
        if (in.unconfirmed == 1 && in.inBandSec < Shooter.STEADY_SEC) {
            return Block.STEADY;
        }
        if (Math.abs(in.hoodErrorDeg) > QbTuning.Hood.TOLERANCE_DEG) {
            return Block.HOOD;
        }
        if (!in.manualAim) {
            if (!in.turretHomed) {
                return Block.TURRET_NOT_HOMED;
            }
            if (in.turretStalled) {
                return Block.TURRET_STALLED;
            }
            if (in.zeroSuspect) {
                return Block.ZERO_SUSPECT;
            }
            if (in.turretFlipping) {
                return Block.TURRET_FLIPPING;
            }
            if (Math.abs(in.turretErrorDeg) > QbTuning.Turret.AIM_TOLERANCE_DEG) {
                return Block.TURRET;
            }
            if (!in.visionFresh) {
                return Block.VISION;
            }
            if (in.zeroUnverified) {
                return Block.ZERO_UNVERIFIED;
            }
            if (in.hiveMidTip) {
                return Block.MID_TIP;
            }
        }
        if (!in.liftAtTarget) {
            return Block.LIFT;
        }
        if (in.sinceLiftMoveSec < QbTuning.Lift.SPINUP_STAGGER_SEC) {
            return Block.SPINUP_STAGGER;
        }
        if (in.robotSpeedMps > Shooter.FIRE_MAX_SPEED_MPS) {
            return Block.MOVING;
        }
        return Block.NONE;
    }
}
