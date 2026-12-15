package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The turret re-home after START (decision A5, 2026-12-12; ARCHITECTURE.md 7.3; TEST-PLAN.md 4.10
 * {@code TurretRehomeTest}). Never in INIT. Always on: with the zero INVALID after START it waits until nothing is
 * firing, turns the turret onto the -200 deg hard stop, re-zeros there, backs off to -185 deg, and checks the tag
 * residual.
 * <ol>
 *   <li><b>WAIT_SAFE</b>: no volley and no shot pending ({@link In#shotPending}: FireMachine not IDLE, the gate crank
 *       open, a ball between S2 and the wheels, or a feed granted), the shovel at STOW or GATE
 *       [VERIFY SHOVEL-v2: the spec's sweep clears the turret group at GATE], the lift in the full-sweep band, not in
 *       G403 and not after 0:00. Nothing turns the turret while it waits.</li>
 *   <li><b>SEEK</b>: toward -200 deg (never +200) with the power at most {@code REHOME_POWER_MAX}, speed-limited from
 *       the relative counts: fast to within {@code REHOME_SLOW_ZONE_RAD} of the predicted stop when the last angle is
 *       trusted ({@code REHOME_TRUST_RAD}), then slow; slow all the way with no known angle.</li>
 *   <li><b>DETECT</b>: under {@code REHOME_DETECT_COUNTS} in {@code REHOME_DETECT_WINDOW_S} with power applied, after
 *       {@code REHOME_SPINUP_S} of motion, held {@code REHOME_DEBOUNCE_S}. With a trusted angle the stop must be within
 *       {@code REHOME_PREDICT_WINDOW_RAD} of the prediction, else REHOME_SUSPECT, a back-off of
 *       {@code REHOME_SUSPECT_BACKOFF_RAD}, and one more seek.</li>
 *   <li><b>SET</b> (one loop): power 0 at once; the superstructure stores the offset from -200 deg
 *       ({@link TurretZero#setFromRehome}) and clears the turret's range latch ({@link #setNow}).</li>
 *   <li><b>BACK_OFF</b>: slowly to {@code REHOME_BACKOFF_TARGET_RAD} (-185 deg).</li>
 *   <li><b>VERIFY</b>: aim and shots resume; a tag residual over {@code REHOME_TAG_RESIDUAL_RAD} within
 *       {@code REHOME_VERIFY_WINDOW_S} is REHOME_MISMATCH (the zero INVALID again, one more try). After
 *       {@code REHOME_MAX_TRIES} failed tries, FAULT for the OpMode.</li>
 * </ol>
 * A G403 or G404 stop, a lost safe condition, or a CH reset mid-seek returns it to WAIT_SAFE. Each try times out
 * after the travel time at the planned speeds plus {@code REHOME_TIMEOUT_MARGIN_S} (about 5 s with a known angle,
 * about 21 s without); a timeout is a failed try. Pure, allocation-free.
 */
@PortedFrom("skeleton:logic/turret/TurretHoming.java")
public final class TurretRehome {
    /** What happened this loop. */
    public enum Event { NONE, STARTED, SUSPECT, SET, MISMATCH, TIMEOUT, ABORTED, RESUMED, FAULT }

    /** Inputs, filled by the superstructure each loop. */
    public static final class In {
        public double tS;
        public double dtS;
        public boolean started;
        public boolean zeroValid;
        public long raw;
        public boolean rawValid;
        /** Turret speed from the relative counts (counts/s). */
        public double countsPerS;
        /** The turret angle estimate (rad) when trusted to {@code REHOME_TRUST_RAD}, else NaN. */
        public double estAngleRad = Double.NaN;
        /** The angle from the new zero (rad), for BACK_OFF and VERIFY. */
        public double angleRad = Double.NaN;
        public boolean shotPending;
        public boolean shovelSafe;
        public boolean liftInSweepBand;
        public boolean g403;
        public boolean afterEnd;
        /** The camera yaw residual (rad) when our HIVE's tags are seen, else NaN. */
        public double tagResidualRad = Double.NaN;
    }

    private static final double CPR = QbConfig.Turret.COUNTS_PER_RAD;
    private static final double STOP_RAD = QbConfig.Turret.ZERO_STOP_RAD;
    private static final int RING = 32;

    // ------------------------------------------------------------------------------------------- tunables
    public double powerMax = 0.2;
    public double fastRadPerS = 2.094;
    public double slowRadPerS = 0.349;
    public double slowZoneRad = 0.349;
    public double trustRad = 0.175;
    public double detectCounts = 30.0;
    public double detectWindowS = 0.15;
    public double spinupS = 0.2;
    public double debounceS = 0.15;
    public double predictWindowRad = 0.262;
    public double suspectBackoffRad = 0.262;
    public double backoffTargetRad = -3.229;
    public double tagResidualRad = 0.052;
    public double verifyWindowS = 5.0;
    public int maxTries = 2;
    public double timeoutMarginS = 1.0;
    /** Speed-loop gain (power per rad/s of speed error per second) [est]. */
    public double speedGain = 0.6;

    private static final String[] NAMES = {
            "Turret.REHOME_POWER_MAX", "Turret.REHOME_FAST_RAD_PER_S", "Turret.REHOME_SLOW_RAD_PER_S",
            "Turret.REHOME_SLOW_ZONE_RAD", "Turret.REHOME_TRUST_RAD", "Turret.REHOME_DETECT_COUNTS",
            "Turret.REHOME_DETECT_WINDOW_S", "Turret.REHOME_SPINUP_S", "Turret.REHOME_DEBOUNCE_S",
            "Turret.REHOME_PREDICT_WINDOW_RAD", "Turret.REHOME_SUSPECT_BACKOFF_RAD", "Turret.REHOME_BACKOFF_TARGET_RAD",
            "Turret.REHOME_TAG_RESIDUAL_RAD", "Turret.REHOME_VERIFY_WINDOW_S", "Turret.REHOME_MAX_TRIES",
            "Turret.REHOME_TIMEOUT_MARGIN_S"};

    private int[] slots;
    private SuperState.Rehome state = SuperState.Rehome.IDLE;
    private Event event = Event.NONE;
    private int tries;
    private boolean suspectUsed;
    private double stateSinceS;
    private double tryStartS;
    private double tryTimeoutS;
    private double power;
    private double drivePower;
    private double predictedStopRaw = Double.NaN;
    private double stallSinceS = Double.NaN;
    private double backoffFromRaw;
    private boolean setNow;
    /** BACK_OFF after a SUSPECT stall (then SEEK again), not after SET. */
    private boolean suspectInFlight;
    private long setRaw;
    private final double[] ringT = new double[RING];
    private final long[] ringRaw = new long[RING];
    private int ringN;
    private int ringHead;

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        powerMax = Math.min(1.0, Math.abs(Superstructure.read(v, slots[0], powerMax)));
        fastRadPerS = Superstructure.read(v, slots[1], fastRadPerS);
        slowRadPerS = Superstructure.read(v, slots[2], slowRadPerS);
        slowZoneRad = Superstructure.read(v, slots[3], slowZoneRad);
        trustRad = Superstructure.read(v, slots[4], trustRad);
        detectCounts = Superstructure.read(v, slots[5], detectCounts);
        detectWindowS = Superstructure.read(v, slots[6], detectWindowS);
        spinupS = Superstructure.read(v, slots[7], spinupS);
        debounceS = Superstructure.read(v, slots[8], debounceS);
        predictWindowRad = Superstructure.read(v, slots[9], predictWindowRad);
        suspectBackoffRad = Superstructure.read(v, slots[10], suspectBackoffRad);
        backoffTargetRad = Superstructure.read(v, slots[11], backoffTargetRad);
        tagResidualRad = Superstructure.read(v, slots[12], tagResidualRad);
        verifyWindowS = Superstructure.read(v, slots[13], verifyWindowS);
        maxTries = Superstructure.readInt(v, slots[14], maxTries);
        timeoutMarginS = Superstructure.read(v, slots[15], timeoutMarginS);
    }

    /** A new OpMode (INIT): IDLE, no tries. */
    public void reset() {
        state = SuperState.Rehome.IDLE;
        event = Event.NONE;
        tries = 0;
        suspectUsed = false;
        power = 0.0;
        setNow = false;
        stallSinceS = Double.NaN;
        ringN = 0;
    }

    /** A CH reset mid-seek (the relative counts restarted): back to WAIT_SAFE. */
    public void chReset(double tS) {
        if (state == SuperState.Rehome.SEEK || state == SuperState.Rehome.DETECT
                || state == SuperState.Rehome.BACK_OFF) {
            go(SuperState.Rehome.WAIT_SAFE, tS);
            event = Event.ABORTED;
        }
    }

    public void update(In in) {
        event = Event.NONE;
        setNow = false;
        power = 0.0;
        if (!in.started) {
            // never in INIT
            if (state != SuperState.Rehome.FAULT) {
                state = SuperState.Rehome.IDLE;
            }
            return;
        }
        switch (state) {
            case IDLE:
                if (!in.zeroValid) {
                    go(SuperState.Rehome.WAIT_SAFE, in.tS);
                }
                break;
            case WAIT_SAFE:
                if (in.zeroValid) {
                    go(SuperState.Rehome.IDLE, in.tS);
                } else if (safe(in) && in.rawValid) {
                    startTry(in);
                }
                break;
            case SEEK:
            case DETECT:
                if (!stillSafe(in) || !in.rawValid) {
                    abort(in.tS);
                    break;
                }
                if (timedOut(in)) {
                    break;
                }
                seek(in);
                break;
            case SET:
                go(SuperState.Rehome.BACK_OFF, in.tS);
                backoffFromRaw = in.raw;
                backOff(in);
                break;
            case BACK_OFF:
                if (!stillSafe(in) || !in.rawValid) {
                    abort(in.tS);
                    break;
                }
                if (timedOut(in)) {
                    break;
                }
                backOff(in);
                break;
            case VERIFY:
                if (!in.zeroValid) {
                    // the jump watch lost it again: a fresh wait
                    go(SuperState.Rehome.WAIT_SAFE, in.tS);
                } else if (!Double.isNaN(in.tagResidualRad) && Math.abs(in.tagResidualRad) > tagResidualRad) {
                    event = Event.MISMATCH;
                    failTry(in.tS);
                } else if (in.tS - stateSinceS >= verifyWindowS - 1e-9) {
                    go(SuperState.Rehome.IDLE, in.tS);
                    tries = 0;
                    suspectUsed = false;
                }
                break;
            default:
                // FAULT: INVALID for the OpMode
                break;
        }
    }

    private boolean safe(In in) {
        return !in.shotPending && stillSafe(in);
    }

    private boolean stillSafe(In in) {
        return in.shovelSafe && in.liftInSweepBand && !in.g403 && !in.afterEnd;
    }

    private void startTry(In in) {
        go(SuperState.Rehome.SEEK, in.tS);
        event = Event.STARTED;
        tryStartS = in.tS;
        stallSinceS = Double.NaN;
        ringN = 0;
        boolean trusted = !Double.isNaN(in.estAngleRad);
        predictedStopRaw = trusted ? in.raw + (STOP_RAD - in.estAngleRad) * CPR : Double.NaN;
        double travel = trusted ? Math.abs(in.estAngleRad - STOP_RAD) + trustRad : 2.0 * Math.abs(STOP_RAD);
        double fastPart = trusted ? Math.max(0.0, travel - slowZoneRad) : 0.0;
        double slowPart = travel - fastPart;
        double back = Math.abs(backoffTargetRad - STOP_RAD) + suspectBackoffRad;
        tryTimeoutS = fastPart / Math.max(1e-3, fastRadPerS) + (slowPart + back) / Math.max(1e-3, slowRadPerS)
                + spinupS + debounceS + timeoutMarginS;
        power = -0.5 * powerMax;
    }

    private void seek(In in) {
        push(in.tS, in.raw);
        double v = in.countsPerS / CPR;
        boolean fast = !Double.isNaN(predictedStopRaw)
                && (in.raw - predictedStopRaw) / CPR > slowZoneRad;
        double want = -(fast ? fastRadPerS : slowRadPerS);
        power = speedLoop(want, v, in.dtS);
        boolean pastSpinup = in.tS - stateSinceS >= spinupS - 1e-9 || state == SuperState.Rehome.DETECT;
        boolean stalled = pastSpinup && windowMoved(in.tS, in.raw) < detectCounts;
        if (!stalled) {
            stallSinceS = Double.NaN;
            if (state == SuperState.Rehome.DETECT) {
                state = SuperState.Rehome.SEEK;
            }
            return;
        }
        if (Double.isNaN(stallSinceS)) {
            stallSinceS = in.tS;
            state = SuperState.Rehome.DETECT;
        }
        if (in.tS - stallSinceS < debounceS - 1e-9) {
            return;
        }
        // the stop is recognized
        power = 0.0;
        if (!Double.isNaN(predictedStopRaw) && Math.abs(in.raw - predictedStopRaw) / CPR > predictWindowRad) {
            event = Event.SUSPECT;
            if (suspectUsed) {
                failTry(in.tS);
                return;
            }
            suspectUsed = true;
            predictedStopRaw = Double.NaN; // the retry trusts nothing
            backoffFromRaw = in.raw;
            go(SuperState.Rehome.BACK_OFF, in.tS);
            return;
        }
        setRaw = in.raw;
        setNow = true;
        event = Event.SET;
        go(SuperState.Rehome.SET, in.tS);
    }

    private void backOff(In in) {
        double v = in.countsPerS / CPR;
        if (!suspectInFlight) {
            // after SET: to -185 deg on the new zero
            if (!Double.isNaN(in.angleRad) && in.angleRad >= backoffTargetRad - 1e-6) {
                power = 0.0;
                go(SuperState.Rehome.VERIFY, in.tS);
                event = Event.RESUMED;
                return;
            }
        } else if ((in.raw - backoffFromRaw) / CPR >= suspectBackoffRad) {
            // after a SUSPECT stall: back off, then seek again (slow, nothing trusted)
            power = 0.0;
            go(SuperState.Rehome.SEEK, in.tS);
            stallSinceS = Double.NaN;
            ringN = 0;
            return;
        }
        power = speedLoop(slowRadPerS, v, in.dtS);
    }


    private void go(SuperState.Rehome s, double tS) {
        if (s == SuperState.Rehome.BACK_OFF) {
            suspectInFlight = state != SuperState.Rehome.SET;
        }
        state = s;
        stateSinceS = tS;
        drivePower = 0.0;
        if (s != SuperState.Rehome.SEEK && s != SuperState.Rehome.DETECT && s != SuperState.Rehome.BACK_OFF) {
            power = 0.0;
        }
    }

    private boolean timedOut(In in) {
        if (in.tS - tryStartS < tryTimeoutS - 1e-9) {
            return false;
        }
        event = Event.TIMEOUT;
        failTry(in.tS);
        return true;
    }

    private void failTry(double tS) {
        tries++;
        power = 0.0;
        suspectUsed = false;
        if (tries >= maxTries) {
            go(SuperState.Rehome.FAULT, tS);
            event = Event.FAULT;
        } else {
            go(SuperState.Rehome.WAIT_SAFE, tS);
        }
    }

    private void abort(double tS) {
        go(SuperState.Rehome.WAIT_SAFE, tS);
        event = Event.ABORTED;
        power = 0.0;
    }

    private double speedLoop(double want, double v, double dtS) {
        // an integrating speed loop: it starts at half the cap each move and keeps its power between loops
        double p = drivePower == 0.0 || Math.signum(drivePower) != Math.signum(want)
                ? 0.5 * powerMax * Math.signum(want) : drivePower;
        double dt = dtS > 0.0 && !Double.isNaN(dtS) ? dtS : 0.0;
        p += speedGain * (want - v) * dt;
        // never push away from the direction asked, never over the cap
        if (want < 0) {
            p = Math.max(-powerMax, Math.min(0.0, p));
        } else {
            p = Math.min(powerMax, Math.max(0.0, p));
        }
        drivePower = p;
        return p;
    }

    private void push(double tS, long raw) {
        ringT[ringHead] = tS;
        ringRaw[ringHead] = raw;
        ringHead = (ringHead + 1) % RING;
        if (ringN < RING) {
            ringN++;
        }
    }

    /** Counts moved over the detect window (a large number until the window is covered). */
    private double windowMoved(double tS, long raw) {
        for (int i = 1; i <= ringN; i++) {
            int k = (ringHead - i + RING * 2) % RING;
            if (tS - ringT[k] >= detectWindowS - 1e-9) {
                return Math.abs(raw - ringRaw[k]);
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    // ------------------------------------------------------------------------------------------- outputs
    public SuperState.Rehome state() {
        return state;
    }

    public Event event() {
        return event;
    }

    /** The re-home drives the turret this loop (its power replaces every other turret command). */
    public boolean ownsTurret() {
        return state == SuperState.Rehome.SEEK || state == SuperState.Rehome.DETECT || state == SuperState.Rehome.SET
                || state == SuperState.Rehome.BACK_OFF;
    }

    /** Turret power this loop (|p| at most {@code REHOME_POWER_MAX}). */
    public double power() {
        return power;
    }

    /** True on the SET loop: store the offset from {@link #setRaw} and clear the turret's range latch. */
    public boolean setNow() {
        return setNow;
    }

    public long setRaw() {
        return setRaw;
    }

    public int tries() {
        return tries;
    }

    public boolean faulted() {
        return state == SuperState.Rehome.FAULT;
    }

    /** This try's timeout (s). */
    public double tryTimeoutS() {
        return tryTimeoutS;
    }
}
