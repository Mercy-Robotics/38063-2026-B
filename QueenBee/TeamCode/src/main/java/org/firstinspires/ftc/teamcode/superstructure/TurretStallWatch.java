package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * In-play stall check for the turret (decision 16 has no homing move, so a wrong hand zero is caught here): the closed loop asks
 * for at least {@link Turret#STALL_WATCH_POWER} while the Through Bore moves less than {@link Turret#STALL_WATCH_MIN_MOVE_DEG} in
 * total over {@link Turret#STALL_WATCH_SEC}. Measured as displacement over the window, not as a per-loop speed, so encoder jitter
 * of a count or two on a stalled, preloaded stop (or a fast loop) cannot keep restarting it. It watches anywhere, including at the
 * starting angle on the stop (the first command drives the turret off the stop; no motion means it is on another stop or jammed).
 * <p>
 * When it trips, the flag latches until {@link #reset} (a driver re-home): the robot then cuts turret power to 0 and blocks
 * auto-fire. It never moves anything itself. Pure Java.
 */
@PortedFrom("skeleton:logic/turret/TurretStallWatch.java")
public final class TurretStallWatch {
    private double windowStartDeg = Double.NaN;
    private double since = Double.NaN;
    private boolean tripped;
    private double trippedAtDeg = Double.NaN;

    /** One loop: the turret angle (deg) and the power sent this loop. Returns true while the flag is set. */
    public boolean update(double angleDeg, double power, double nowSec) {
        if (tripped) {
            return true;
        }
        if (Math.abs(power) < Turret.STALL_WATCH_POWER || Double.isNaN(angleDeg)) {
            since = Double.NaN;
            windowStartDeg = Double.NaN;
            return false;
        }
        if (Double.isNaN(since) || Math.abs(angleDeg - windowStartDeg) > Turret.STALL_WATCH_MIN_MOVE_DEG) {
            // Pushing started, or the turret moved: start a new window here.
            since = nowSec;
            windowStartDeg = angleDeg;
            return false;
        }
        if (nowSec - since >= Turret.STALL_WATCH_SEC) {
            tripped = true;
            trippedAtDeg = angleDeg;
        }
        return tripped;
    }

    public boolean tripped() {
        return tripped;
    }

    /** The turret angle (deg) where it stalled, NaN if it has not. */
    public double trippedAtDeg() {
        return trippedAtDeg;
    }

    public void reset() {
        tripped = false;
        trippedAtDeg = Double.NaN;
        since = Double.NaN;
        windowStartDeg = Double.NaN;
    }
}
