package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;

/**
 * The lift's states: ZERO_UNKNOWN, DOWN, MOVING, UP, REZERO. Heights in meters.
 * <ul>
 * <li>Zero: the INIT confirm takes it on the bottom stop. Otherwise REZERO, only after START, pushes down gently until
 * the lift is still.</li>
 * <li>The lift moves only with the shovel at STOW or GATE. A REZERO also runs while the shovel waits for the lift.
 * </li>
 * <li>It stays down except for the MANUAL raise hold and a volley, and over {@link #upMaxMps} only on a planned
 * drive.</li>
 * <li>A move up that times out goes back down and is not retried until the ask changes.</li>
 * <li>A move down that stalls near the bottom stop, where the controller's end cap leaves too little power to finish,
 * ends as a REZERO.</li>
 * </ul>
 */
public final class LiftMachine {
    public static final double SOFT_LOW_M = QbConfig.Lift.SOFT_LOW_M;
    public static final double SOFT_HIGH_M = QbConfig.Lift.SOFT_HIGH_M;
    public static final double COUNTS_PER_M = QbConfig.Lift.COUNTS_PER_M;

    public enum Drive { OFF, POSITION, POWER }

    public static final class In {
        public double tS;
        /** REZERO may move. */
        public boolean started;
        public boolean initConfirm;
        public long rawCounts;
        public double countsPerS;
        /** Not stale, and connected. */
        public boolean fresh = true;
        public boolean shovelClear = true;
        /** MANUAL D-pad right. */
        public boolean upHold;
        public double robotSpeedMps;
        /** A planned drive is on its way to a scoring spot: its path brakes before every wall and robot. */
        public boolean planned;
        /** PARK, FLOWER, or the forced park. */
        public boolean forceDown;
        public boolean rezeroAsked;
        public boolean disabled;
    }

    /** Below the top's slow zone: inside it the power cap cannot lift the carriage, so a higher goal never settles. */
    public double upM = 0.125;
    public double downM = SOFT_LOW_M;
    /**
     * Up only to this speed unless a planned drive asks for it (m/s). On the open field the limit is not speed but the
     * acceleration, and {@code AccelCaps} holds that under the raised robot's tipping limit at any speed. This is the
     * bump: a driver may hit a wall or a robot at this speed with the lift up and the robot rocks back.
     * VERIFY on the robot: drive, brake, and turn hard with the lift at each height.
     */
    public double upMaxMps = AccelCaps.BUMP_LIFT_UP_MPS;
    public double moveTimeoutS = 2.0;
    public double rezeroPower = -0.2;
    public double rezeroStillS = 0.3;
    public double rezeroStillCountsPerS = 5.0;
    public double rezeroTimeoutS = 3.0;
    public double atTolM = 0.004;
    /** A stalled move down ends as a REZERO only this close to the bottom stop: a jam higher up is no zero (m). */
    public double seatZoneM = 0.020;

    private static final String[] NAMES = {"Lift.UP_MM", "Lift.DOWN_MM"};
    private final Tunables tunables = new Tunables(NAMES);
    private SuperState.Lift state = SuperState.Lift.ZERO_UNKNOWN;
    private boolean zeroValid;
    private long zeroCounts;
    private double sinceS;
    private double stillSinceS = Double.NaN;
    private double goalM = SOFT_LOW_M;
    private Drive drive = Drive.OFF;
    private double power;
    private Refusal refusal = Refusal.NONE;
    private double heightM = Double.NaN;
    private double failedWantM = Double.NaN;
    private boolean rezeroGaveUp;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            upM = tunables.get(0, upM * 1000.0) / 1000.0;
            downM = tunables.get(1, downM * 1000.0) / 1000.0;
        }
    }

    public void reset() {
        state = SuperState.Lift.ZERO_UNKNOWN;
        zeroValid = false;
        drive = Drive.OFF;
        refusal = Refusal.NONE;
        failedWantM = Double.NaN;
        rezeroGaveUp = false;
    }

    /** The lift rests on its bottom stop. */
    public void setZero(long rawAtBottom) {
        zeroCounts = rawAtBottom;
        zeroValid = true;
        rezeroGaveUp = false;
        state = SuperState.Lift.DOWN;
    }

    /** The encoder may have reset. */
    public void invalidate() {
        zeroValid = false;
        state = SuperState.Lift.ZERO_UNKNOWN;
    }

    public void update(In in, SuperState s) {
        refusal = Refusal.NONE;
        drive = Drive.OFF;
        power = 0.0;
        double t = in.tS;
        if (in.initConfirm && !in.started && in.fresh) {
            setZero(in.rawCounts);
        }
        if (in.rezeroAsked && in.fresh && state != SuperState.Lift.REZERO) {
            zeroValid = false;
            state = SuperState.Lift.ZERO_UNKNOWN;
            rezeroGaveUp = false;
        }
        heightM = zeroValid && in.fresh ? (in.rawCounts - zeroCounts) / COUNTS_PER_M : Double.NaN;

        // never move on a reading that may be zeroed
        if (!in.disabled && in.fresh) {
            if (zeroValid) {
                move(in, t);
            } else {
                rezero(in, t);
            }
        }
        s.lift = state;
        publish(s, in);
    }

    private void rezero(In in, double t) {
        if (!in.started || !in.shovelClear || rezeroGaveUp) {
            state = SuperState.Lift.ZERO_UNKNOWN;
            return;
        }
        if (state != SuperState.Lift.REZERO) {
            state = SuperState.Lift.REZERO;
            sinceS = t;
            stillSinceS = Double.NaN;
        }
        boolean seated = still(in, t) && t - sinceS >= rezeroStillS - 1e-9;
        if (seated) {
            setZero(in.rawCounts);
        } else if (t - sinceS >= rezeroTimeoutS - 1e-9) {
            // stop pushing; the zero stays unknown until the next REZERO ask or OpMode
            refusal = Refusal.WAIT_TIMEOUT;
            state = SuperState.Lift.ZERO_UNKNOWN;
            sinceS = t;
            rezeroGaveUp = true;
        } else {
            drive = Drive.POWER;
            power = rezeroPower;
        }
    }

    /** The encoder has been still for {@link #rezeroStillS}. */
    private boolean still(In in, double t) {
        if (!(Math.abs(in.countsPerS) <= rezeroStillCountsPerS)) {
            stillSinceS = Double.NaN;
        } else if (Double.isNaN(stillSinceS)) {
            stillSinceS = t;
        }
        return !Double.isNaN(stillSinceS) && t - stillSinceS >= rezeroStillS - 1e-9;
    }

    private void move(In in, double t) {
        boolean up = in.upHold && !in.forceDown && (in.planned || Math.abs(in.robotSpeedMps) <= upMaxMps);
        double want = up ? upM : downM;
        want = Math.max(SOFT_LOW_M, Math.min(SOFT_HIGH_M, want));
        if (!Double.isNaN(failedWantM)) {
            // a timed-out move stays given up until the ask changes
            if (Math.abs(want - failedWantM) <= 1e-9) {
                want = downM;
            } else {
                failedWantM = Double.NaN;
            }
        }
        if (!in.shovelClear) {
            // the shovel is out: hold here
            refusal = in.upHold ? Refusal.LIFT_SHOVEL_OUT : Refusal.NONE;
            drive = Drive.POSITION;
            goalM = Double.isNaN(heightM) ? downM : Math.max(SOFT_LOW_M, Math.min(SOFT_HIGH_M, heightM));
        } else {
            if (Math.abs(want - goalM) > 1e-9) {
                sinceS = t;
            }
            goalM = want;
            drive = Drive.POSITION;
        }
        boolean at = !Double.isNaN(heightM) && Math.abs(heightM - goalM) <= atTolM;
        if (at) {
            state = goalM <= downM + atTolM ? SuperState.Lift.DOWN : SuperState.Lift.UP;
            stillSinceS = Double.NaN;
        } else {
            state = SuperState.Lift.MOVING;
            boolean stalled = still(in, t);
            if (stalled && in.started && in.shovelClear && goalM <= downM + atTolM && heightM <= downM + seatZoneM) {
                zeroValid = false;
                heightM = Double.NaN;
                rezeroGaveUp = false;
                rezero(in, t);
                return;
            }
            if (t - sinceS >= moveTimeoutS - 1e-9 && goalM > downM + atTolM) {
                refusal = Refusal.WAIT_TIMEOUT;
                failedWantM = goalM;
                goalM = downM;
                sinceS = t;
            }
        }
    }

    private void publish(SuperState s, In in) {
        s.liftKnown = zeroValid && in.fresh;
        s.liftM = Double.isNaN(heightM) ? 0.0 : heightM;
        s.liftSpeedMps = in.fresh ? in.countsPerS / COUNTS_PER_M : 0.0;
        s.liftZeroValid = zeroValid;
        s.liftZeroCounts = zeroCounts;
    }

    public SuperState.Lift state() {
        return state;
    }

    public Drive drive() {
        return drive;
    }

    public double goalM() {
        return goalM;
    }

    public double power() {
        return power;
    }

    public boolean zeroValid() {
        return zeroValid;
    }

    public long zeroCounts() {
        return zeroCounts;
    }

    /** NaN with no zero or a stale reading. */
    public double heightM() {
        return heightM;
    }

    /** The shovel may leave STOW and GATE only now. */
    public boolean down() {
        return zeroValid && state == SuperState.Lift.DOWN;
    }

    public Refusal refusal() {
        return refusal;
    }
}
