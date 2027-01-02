package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The lift's states: ZERO_UNKNOWN, DOWN, MOVING, UP, REZERO. Heights in meters.
 * <ul>
 * <li>Zero: the INIT confirm takes it on the bottom stop. Otherwise REZERO, only after START, pushes down gently until
 * the lift is still. An unplugged encoder is always still, so a REZERO that saw no counts first pushes up until the
 * count moves, then down again; with no counts the zero is refused.</li>
 * <li>With the shovel out that push would pass the 5 mm the shovel allows (ClearanceMap CI-1). A REZERO with no counts
 * then only pushes down, longer than the whole travel takes, and holds that as a provisional zero, good for one thing:
 * the bail may be stowed. With the bail at STOW the REZERO above runs and makes the zero final or drops it. Known
 * limit: a lift jammed part way up reads as down.</li>
 * <li>The lift moves only with the shovel at STOW or GATE. A REZERO also runs while the shovel waits for the lift.
 * </li>
 * <li>It stays down except for the MANUAL raise hold from a nearly still robot.</li>
 * <li>A move up that times out goes back down and is not retried until the ask changes.</li>
 * <li>A move up that gets no counts in {@link #rezeroProbeS} drops the zero, even the INIT confirm's: in INIT nothing
 * moves, so an unplugged encoder cannot be told from a lift on its stop until then. Only time with a fresh reading and
 * upward power really sent counts, as in the REZERO's upward push. A raise that has counted is not judged again, so a
 * lift that sinks unpowered keeps its zero.</li>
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
        /** Upward power really went to the motor since the last loop. */
        public boolean upSent = true;
        public boolean shovelClear = true;
        /** The shovel is out (neither STOW nor GATE). */
        public boolean shovelOut;
        public boolean bailStowed;
        /** MANUAL D-pad right. */
        public boolean upHold;
        /** For the manual raise rule (m/s). */
        public double robotSpeedMps;
        /** PARK, FLOWER, or the forced park. */
        public boolean forceDown;
        public boolean rezeroAsked;
        public boolean disabled;
    }

    public double upM = SOFT_HIGH_M;
    public double downM = SOFT_LOW_M;
    public double manualStillMps = 0.3;
    public double moveTimeoutS = 2.0;
    public double rezeroPower = -0.2;
    public double rezeroStillS = 0.3;
    public double rezeroStillCountsPerS = 5.0;
    public double rezeroTimeoutS = 3.0;
    public double atTolM = 0.004;
    /** The upward push that proves the encoder counts. VERIFY: it must lift the empty carriage. */
    public double rezeroProbePower = 0.25;
    /** Longest upward push with no counts (s): about 5 cm at this power. VERIFY */
    public double rezeroProbeS = 0.4;
    /** A count move that proves the encoder, about 2 mm. */
    public double rezeroMoveCounts = 10.0;
    /** The downward push with the shovel out (s): the whole travel takes an estimated 2.1 s at 9 V. MEASURE */
    public double rezeroBailPushS = 3.0;
    /** A stalled move down ends as a REZERO only this close to the bottom stop: a jam higher up is no zero (m). */
    public double seatZoneM = 0.020;
    /** Less power than this is no upward push: a held height gets only the gravity term (kG 0.04). */
    public double mustLiftPower = 0.1;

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
    private long moveStartRaw;
    /** This raise has moved the count, so it is not judged again. */
    private boolean raiseCounted;
    private long rezeroStartRaw;
    private boolean rezeroCounted;
    /** Start of the upward push; NaN: pushing down. */
    private double probeSinceS = Double.NaN;
    private boolean noCounts;
    /** Time of the running upward push that was really sent and read (s). */
    private double pushS;
    /** The same, downward, in this REZERO (s). */
    private double downS;
    private boolean provisional;
    private boolean timedPush;
    private double lastS = Double.NaN;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            upM = tunables.get(0, upM * 1000.0) / 1000.0;
            downM = tunables.get(1, downM * 1000.0) / 1000.0;
        }
    }

    public void reset() {
        state = SuperState.Lift.ZERO_UNKNOWN;
        zeroValid = false;
        provisional = false;
        drive = Drive.OFF;
        refusal = Refusal.NONE;
        failedWantM = Double.NaN;
        rezeroGaveUp = false;
        noCounts = false;
    }

    /** The lift rests on its bottom stop. */
    public void setZero(long rawAtBottom) {
        zeroCounts = rawAtBottom;
        zeroValid = true;
        provisional = false;
        rezeroGaveUp = false;
        noCounts = false;
        state = SuperState.Lift.DOWN;
    }

    /** The encoder may have reset. */
    public void invalidate() {
        zeroValid = false;
        provisional = false;
        state = SuperState.Lift.ZERO_UNKNOWN;
    }

    public void update(In in, SuperState s) {
        boolean pushedDown = drive == Drive.POWER && power < 0.0;
        refusal = Refusal.NONE;
        drive = Drive.OFF;
        power = 0.0;
        timedPush = false;
        double t = in.tS;
        if (in.fresh && pushedDown && t > lastS) {
            downS += Math.min(t - lastS, rezeroProbeS / 2.0);
        }
        if (in.fresh && in.upSent && t > lastS) {
            // capped: one long loop, which may have sent the power only at its end, cannot prove no counts alone
            pushS += Math.min(t - lastS, rezeroProbeS / 2.0);
        }
        lastS = t;
        if (in.initConfirm && !in.started && in.fresh) {
            setZero(in.rawCounts);
        }
        if (in.rezeroAsked && in.fresh && state != SuperState.Lift.REZERO) {
            zeroValid = false;
            provisional = false;
            state = SuperState.Lift.ZERO_UNKNOWN;
            rezeroGaveUp = false;
            noCounts = false;
        }
        heightM = zeroValid && in.fresh ? (in.rawCounts - zeroCounts) / COUNTS_PER_M : Double.NaN;

        // never move on a reading that may be zeroed
        if (!in.disabled && in.fresh) {
            if (provisional && !in.bailStowed) {
                // the height is not proven: nothing moves the lift while the bail comes in
                state = SuperState.Lift.DOWN;
                refusal = in.upHold ? Refusal.LIFT_SHOVEL_OUT : Refusal.NONE;
            } else if (zeroValid && !provisional) {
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
            rezeroStartRaw = in.rawCounts;
            rezeroCounted = false;
            probeSinceS = Double.NaN;
            downS = 0.0;
        }
        rezeroCounted |= Math.abs(in.rawCounts - rezeroStartRaw) >= rezeroMoveCounts;
        if (!Double.isNaN(probeSinceS) && in.shovelOut && !rezeroCounted) {
            // the bail fell during the probe: no more up
            probeSinceS = Double.NaN;
            downS = 0.0;
        }
        if (!Double.isNaN(probeSinceS)) {
            if (!rezeroCounted) {
                if (pushS >= rezeroProbeS - 1e-9) {
                    noCounts = true;
                    giveUp(t);
                } else {
                    drive = Drive.POWER;
                    power = rezeroProbePower;
                }
                return;
            }
            probeSinceS = Double.NaN; // it counts: down again
            stillSinceS = Double.NaN;
        }
        if (in.shovelOut && !rezeroCounted) {
            if (downS >= rezeroBailPushS - 1e-9) {
                setZero(in.rawCounts);
                provisional = true;
            } else {
                timedPush = true;
                drive = Drive.POWER;
                power = rezeroPower;
            }
            return;
        }
        boolean seated = still(in, t) && t - sinceS >= rezeroStillS - 1e-9;
        if (seated && !rezeroCounted) {
            probeSinceS = t;
            pushS = 0.0;
            drive = Drive.POWER;
            power = rezeroProbePower;
        } else if (seated) {
            setZero(in.rawCounts);
        } else if (t - sinceS >= rezeroTimeoutS - 1e-9) {
            giveUp(t);
        } else {
            drive = Drive.POWER;
            power = rezeroPower;
        }
    }

    /** Stop pushing; the zero stays unknown until the next REZERO ask or OpMode. */
    private void giveUp(double t) {
        refusal = Refusal.WAIT_TIMEOUT;
        state = SuperState.Lift.ZERO_UNKNOWN;
        sinceS = t;
        rezeroGaveUp = true;
        if (provisional) {
            provisional = false;
            zeroValid = false;
            heightM = Double.NaN;
        }
    }

    /** The zero is from the timed push with the shovel out, and the encoder has not answered yet. */
    public boolean provisional() {
        return provisional;
    }

    /** The timed push with the shovel out runs: the lift is meant to rest on its stop, so that is no jam. */
    public boolean timedPush() {
        return timedPush;
    }

    /** The zero was refused: power moved no counts. */
    public boolean noCounts() {
        return noCounts;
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
        boolean up = in.upHold && !in.forceDown && Math.abs(in.robotSpeedMps) <= manualStillMps;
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
            if (Math.abs(want - goalM) > 1e-9 || !in.started) {
                sinceS = t;
                moveStartRaw = in.rawCounts;
                raiseCounted = false;
                pushS = 0.0;
            }
            goalM = want;
            drive = Drive.POSITION;
        }
        raiseCounted |= Math.abs(in.rawCounts - moveStartRaw) >= rezeroMoveCounts;
        boolean at = !Double.isNaN(heightM) && Math.abs(heightM - goalM) <= atTolM;
        if (at) {
            state = goalM <= downM + atTolM ? SuperState.Lift.DOWN : SuperState.Lift.UP;
            stillSinceS = Double.NaN;
        } else {
            state = SuperState.Lift.MOVING;
            // shortcut: a D-pad tap under rezeroProbeS is not judged; judge it at release if that happens on the robot
            if (in.started && in.shovelClear && goalM > downM + atTolM && pushS >= rezeroProbeS - 1e-9
                    && !raiseCounted) {
                // the reading proves nothing, so it must not pass for DOWN
                zeroValid = false;
                heightM = Double.NaN;
                noCounts = true;
                drive = Drive.OFF;
                giveUp(t);
                return;
            }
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
        s.liftKnown = zeroValid && !provisional && in.fresh;
        s.liftM = Double.isNaN(heightM) ? 0.0 : heightM;
        s.liftSpeedMps = in.fresh ? in.countsPerS / COUNTS_PER_M : 0.0;
        s.liftZeroValid = zeroValid && !provisional;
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
