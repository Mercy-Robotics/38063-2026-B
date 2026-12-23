package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Match time left, from the OpMode's own start time (the SDK gives no field timer). AUTO is 30 s; TELEOP is 120 s.
 * Pure Java: the caller passes the time.
 */
@PortedFrom("skeleton:logic/game/MatchClock.java")
public final class MatchClock {
    public static final double AUTO_SEC = 30.0;
    public static final double TELEOP_SEC = 120.0;

    private final double lengthSec;
    private double startSec = Double.NaN;

    private MatchClock(double lengthSec) {
        this.lengthSec = lengthSec;
    }

    public static MatchClock auto() {
        return new MatchClock(AUTO_SEC);
    }

    public static MatchClock teleop() {
        return new MatchClock(TELEOP_SEC);
    }

    /** Call at PLAY. */
    public void start(double nowSec) {
        startSec = nowSec;
    }

    public boolean started() {
        return !Double.isNaN(startSec);
    }

    /** Seconds since PLAY (0 before). */
    public double elapsed(double nowSec) {
        return started() ? Math.max(0.0, nowSec - startSec) : 0.0;
    }

    /** Seconds left in this period (the full length before PLAY, 0 after the end). */
    public double left(double nowSec) {
        return Math.max(0.0, lengthSec - elapsed(nowSec));
    }

    /** True once the period is over (G403, G404: no powered motion). */
    public boolean over(double nowSec) {
        return started() && left(nowSec) <= 0.0;
    }
}
