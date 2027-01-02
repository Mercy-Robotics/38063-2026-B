package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Re-homes the turret after START when its zero is INVALID: it turns onto the -200 deg hard stop, re-zeros there, and
 * backs off.
 * <ul>
 * <li>WAIT_SAFE: no shot pending, the shovel at STOW or GATE [VERIFY SHOVEL-v2], the lift down, not in G403, and not
 * after 0:00. Losing one of the last four aborts a try.</li>
 * <li>SEEK, DETECT: always toward -200 deg, speed-limited. The stop is a stall; with a trusted start angle it must also
 * be near the predicted count, else the turret backs off and seeks once more.</li>
 * <li>After a dead or blocked encoder ({@link TurretZero#encoderDead}) a stall with no counts moved, or away from the
 * predicted count, is FAULT at once: the encoder is dead, or the turret is still blocked. So is a lost old angle: no
 * stop could be told from an obstacle.</li>
 * <li>SET (one loop), then BACK_OFF to {@link #backoffTargetRad}.</li>
 * <li>VERIFY: aim and shots resume. Here and later, a large tag residual makes the zero INVALID again.</li>
 * </ul>
 * Each try has a timeout. After {@link #maxTries} failed tries it is FAULT for the OpMode.
 */
public final class TurretRehome {
    public enum Event { NONE, STARTED, SUSPECT, SET, MISMATCH, TIMEOUT, ABORTED, RESUMED, FAULT }

    public static final class In {
        public double tS;
        public double dtS;
        public boolean started;
        public boolean zeroValid;
        public long raw;
        public boolean rawValid;
        /** The count did not follow the turret, and has not moved since. */
        public boolean encoderDead;
        /** The turret was blocked: a stop away from {@link #estAngleRad} is an obstacle, and NaN there is FAULT. */
        public boolean mustMatch;
        /** A hand zero stalled at once: back off first, which also shows whether the encoder counts. */
        public boolean backOffFirst;
        /** From the relative counts (counts/s). */
        public double countsPerS;
        /** The turret angle (rad) when trusted, else NaN. */
        public double estAngleRad = Double.NaN;
        /** The angle from the new zero (rad). */
        public double angleRad = Double.NaN;
        public boolean shotPending;
        public boolean shovelSafe;
        public boolean liftInSweepBand;
        public boolean g403;
        public boolean afterEnd;
        /** The turret's error by the tags (rad), filtered over frames; NaN when they can't tell. */
        public double tagResidualRad = Double.NaN;
    }

    private static final double CPR = QbConfig.Turret.COUNTS_PER_RAD;
    private static final double STOP_RAD = QbConfig.Turret.ZERO_STOP_RAD;
    private static final int RING = 32;

    public double powerMax = 0.2;
    public double fastRadPerS = 2.094;
    public double slowRadPerS = 0.349;
    public double slowZoneRad = 0.349;
    public double trustRad = 0.175;
    public double detectCounts = 30.0;
    public double detectWindowS = 0.15;
    public double spinupS = 0.2;
    public double debounceS = 0.15;
    /**
     * 2 deg, the spread of a found stop: the 2 mm TPU pad pressed flat at r 118 mm (1.0 deg), {@link #detectCounts} of
     * creep (0.5 deg), and 0.1 mm of encoder gear backlash (0.1 deg), rounded up. Keep it far under the 10 deg between
     * the soft limit and the stop. VERIFY
     */
    public double predictWindowRad = 0.035;
    public double suspectBackoffRad = 0.262;
    public double backoffTargetRad = -3.229;
    /**
     * 6 deg: a good zero is within 2 deg of spread plus the heading's error, and a larger error than this must not pass
     * with 10 deg between the soft limit and the stop. VERIFY
     */
    public double tagResidualRad = 0.105;
    public double verifyWindowS = 5.0;
    public int maxTries = 2;
    public double timeoutMarginS = 1.0;
    /** Backing off this long with no counts is a dead encoder or a blocked turret (s). */
    public double deadS = 1.0;
    /** Power per rad/s of speed error per second. */
    public double speedGain = 0.6;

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
    private boolean suspectInFlight;
    private long setRaw;
    private final double[] ringT = new double[RING];
    private final long[] ringRaw = new long[RING];
    private int ringN;
    private int ringHead;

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
        if (in.mustMatch && Double.isNaN(in.estAngleRad) && state != SuperState.Rehome.FAULT) {
            go(SuperState.Rehome.FAULT, in.tS);
            event = Event.FAULT;
            return;
        }
        if (in.zeroValid && Math.abs(in.tagResidualRad) > tagResidualRad) {
            failTry(in.tS);
            event = Event.MISMATCH; // on the last try too: the zero must go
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
                if (mayMove(in)) {
                    seek(in);
                }
                break;
            case SET:
                go(SuperState.Rehome.BACK_OFF, in.tS);
                backoffFromRaw = in.raw;
                backOff(in);
                break;
            case BACK_OFF:
                if (mayMove(in)) {
                    backOff(in);
                }
                break;
            case VERIFY:
                if (!in.zeroValid) {
                    // the jump watch lost it again: a fresh wait
                    go(SuperState.Rehome.WAIT_SAFE, in.tS);
                } else if (in.tS - stateSinceS >= verifyWindowS - 1e-9) {
                    go(SuperState.Rehome.IDLE, in.tS);
                    suspectUsed = false;
                }
                break;
            default:
                break;
        }
    }

    /** The tags agree with the new zero. */
    public void tagsAgree() {
        tries = 0;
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
        if (in.backOffFirst) {
            backoffFromRaw = in.raw;
            go(SuperState.Rehome.BACK_OFF, in.tS);
            power = 0.5 * powerMax;
        }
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
        power = 0.0;
        boolean wrongPlace = !Double.isNaN(predictedStopRaw)
                && Math.abs(in.raw - predictedStopRaw) / CPR > predictWindowRad;
        if (in.encoderDead || in.mustMatch && wrongPlace) {
            go(SuperState.Rehome.FAULT, in.tS);
            event = Event.FAULT;
            return;
        }
        if (wrongPlace) {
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
        if (suspectInFlight && in.encoderDead && in.tS - stateSinceS >= deadS - 1e-9) {
            power = 0.0;
            go(SuperState.Rehome.FAULT, in.tS);
            event = Event.FAULT;
            return;
        }
        if (!suspectInFlight) {
            // after SET: back off on the new zero
            if (!Double.isNaN(in.angleRad) && in.angleRad >= backoffTargetRad - 1e-6) {
                power = 0.0;
                go(SuperState.Rehome.VERIFY, in.tS);
                event = Event.RESUMED;
                return;
            }
        } else if ((in.raw - backoffFromRaw) / CPR >= suspectBackoffRad) {
            // after a SUSPECT stall: back off, then seek again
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

    /** Aborts the try when it is no longer safe, and fails it on its timeout. */
    private boolean mayMove(In in) {
        if (!stillSafe(in) || !in.rawValid) {
            go(SuperState.Rehome.WAIT_SAFE, in.tS);
            event = Event.ABORTED;
            return false;
        }
        if (in.tS - tryStartS >= tryTimeoutS - 1e-9) {
            event = Event.TIMEOUT;
            failTry(in.tS);
            return false;
        }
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

    private double speedLoop(double want, double v, double dtS) {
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

    /** Counts moved over the detect window; infinite until the window is covered. */
    private double windowMoved(double tS, long raw) {
        for (int i = 1; i <= ringN; i++) {
            int k = (ringHead - i + RING * 2) % RING;
            if (tS - ringT[k] >= detectWindowS - 1e-9) {
                return Math.abs(raw - ringRaw[k]);
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    public SuperState.Rehome state() {
        return state;
    }

    public Event event() {
        return event;
    }

    /** The re-home's power then replaces every other turret command. */
    public boolean ownsTurret() {
        return state == SuperState.Rehome.SEEK || state == SuperState.Rehome.DETECT || state == SuperState.Rehome.SET
                || state == SuperState.Rehome.BACK_OFF;
    }

    public double power() {
        return power;
    }

    /** The SET loop: the superstructure stores the offset from {@link #setRaw} and clears the range latch. */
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

    public double tryTimeoutS() {
        return tryTimeoutS;
    }
}
