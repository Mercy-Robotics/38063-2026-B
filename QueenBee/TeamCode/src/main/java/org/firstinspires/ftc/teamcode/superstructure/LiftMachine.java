package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The lift's states (ARCHITECTURE.md 10.2 and 7.3; M5-PLAN.md G11), adapted from the skeleton's {@code LiftLogic}:
 * ZERO_UNKNOWN, DOWN, MOVING, UP, REZERO.
 * <ul>
 *   <li><b>Zero</b>: an offset in counts, never an encoder write. The INIT confirm takes it with the lift resting on its
 *       bottom stop (the setup rule); otherwise REZERO runs after START only (never in INIT: no motion before START):
 *       a low downward power until the speed is still for {@link #rezeroStillS}, with a timeout.</li>
 *   <li><b>Moves only with the shovel STOW or GATE</b> (M5-PLAN.md 5.3; clearance rule CI-1); otherwise it holds where
 *       it is.</li>
 *   <li><b>{@code AUTO_RAISE} off</b> (G11): the lift stays down except the MANUAL D-pad right hold, which raises it
 *       only under {@link #manualStillMps}; released = down.</li>
 *   <li>Every move has a timeout ({@link #moveTimeoutS}); a timed-out move goes back down and refuses with
 *       {@link Refusal#WAIT_TIMEOUT}.</li>
 * </ul>
 * Heights in meters (SI). Pure, preallocated.
 */
@PortedFrom("skeleton:logic/lift/LiftLogic.java")
public final class LiftMachine {
    public static final double SOFT_LOW_M = QbConfig.Lift.SOFT_LOW_M;
    public static final double SOFT_HIGH_M = QbConfig.Lift.SOFT_HIGH_M;
    public static final double COUNTS_PER_M = QbConfig.Lift.COUNTS_PER_M;

    /** What the lift controller should do this loop. */
    public enum Drive { OFF, POSITION, POWER }

    /** One loop's inputs. */
    public static final class In {
        public double tS;
        /** The match has started (REZERO may move). */
        public boolean started;
        public boolean initConfirm;
        public long rawCounts;
        public double countsPerS;
        /** The lift's readings are fresh (not EH-stale, connected, finite). */
        public boolean fresh = true;
        /** The shovel is at STOW or GATE. */
        public boolean shovelClear = true;
        /** MANUAL D-pad right held. */
        public boolean upHold;
        /** The robot's speed (m/s) for the manual raise rule. */
        public double robotSpeedMps;
        /** AUTO_RAISE's advised height (m) from the shot solution; NaN = none. */
        public double advisedM = Double.NaN;
        /** Force the lift down (PARK, a fault, the forced park). */
        public boolean forceDown;
        /** EH loss asked for a re-zero after the link came back. */
        public boolean rezeroAsked;
        public boolean disabled;
    }

    // ------------------------------------------------------------------------------------------- tunables (Lift.*)
    public boolean autoRaise = false;
    public double upM = SOFT_HIGH_M;
    public double downM = SOFT_LOW_M;
    public double manualStillMps = 0.3;
    public double moveTimeoutS = 2.0;
    public double rezeroPower = -0.25;
    public double rezeroStillS = 0.2;
    public double rezeroStillCountsPerS = 20.0;
    public double rezeroTimeoutS = 2.0;
    public double atTolM = 0.003;

    private int[] slots;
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

    /** The bound tunables ({@code QbTuning.Lift}; mm values are converted to m). */
    private static final String[] NAMES = {
            "Lift.AUTO_RAISE", "Lift.UP_MM", "Lift.DOWN_MM", "Lift.MANUAL_STILL_MPS", "Lift.REZERO_POWER",
            "Lift.HOME_STALL_SEC", "Lift.HOME_STALL_TICKS_PER_SEC", "Lift.HOME_TIMEOUT_SEC", "Lift.TOLERANCE_MM"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        autoRaise = Superstructure.readBool(v, slots[0], autoRaise);
        upM = Superstructure.read(v, slots[1], upM * 1000.0) / 1000.0;
        downM = Superstructure.read(v, slots[2], downM * 1000.0) / 1000.0;
        manualStillMps = Superstructure.read(v, slots[3], manualStillMps);
        rezeroPower = -Math.abs(Superstructure.read(v, slots[4], rezeroPower));
        rezeroStillS = Superstructure.read(v, slots[5], rezeroStillS);
        rezeroStillCountsPerS = Superstructure.read(v, slots[6], rezeroStillCountsPerS);
        rezeroTimeoutS = Superstructure.read(v, slots[7], rezeroTimeoutS);
        atTolM = Superstructure.read(v, slots[8], atTolM * 1000.0) / 1000.0;
    }

    /** A new OpMode: the zero unknown (a hand-off carries it in through {@link #setZero}). */
    public void reset() {
        state = SuperState.Lift.ZERO_UNKNOWN;
        zeroValid = false;
        drive = Drive.OFF;
        refusal = Refusal.NONE;
        failedWantM = Double.NaN;
        rezeroGaveUp = false;
    }

    /** The zero from a hand-off or the INIT confirm (the lift on its bottom stop). */
    public void setZero(long rawAtBottom) {
        zeroCounts = rawAtBottom;
        zeroValid = true;
        rezeroGaveUp = false;
        state = SuperState.Lift.DOWN;
    }

    /** EH loss: the zero cannot be trusted (the encoder may have reset). */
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

        if (in.disabled || !in.fresh) {
            // stale, never data: no move on a reading that may be zeroed
            s.lift = state;
            publish(s, in);
            return;
        }
        if (!zeroValid) {
            if (in.started && in.shovelClear && !rezeroGaveUp) {
                if (state != SuperState.Lift.REZERO) {
                    state = SuperState.Lift.REZERO;
                    sinceS = t;
                    stillSinceS = Double.NaN;
                }
                drive = Drive.POWER;
                power = rezeroPower;
                boolean still = Math.abs(in.countsPerS) <= rezeroStillCountsPerS;
                if (still) {
                    if (Double.isNaN(stillSinceS)) {
                        stillSinceS = t;
                    }
                } else {
                    stillSinceS = Double.NaN;
                }
                boolean seated = !Double.isNaN(stillSinceS) && t - stillSinceS >= rezeroStillS - 1e-9
                        && t - sinceS >= rezeroStillS - 1e-9;
                if (seated) {
                    setZero(in.rawCounts);
                    drive = Drive.OFF;
                    power = 0.0;
                } else if (t - sinceS >= rezeroTimeoutS - 1e-9) {
                    // timed out: stop pushing; stays unknown (the lift is refused for shots that need height)
                    drive = Drive.OFF;
                    power = 0.0;
                    refusal = Refusal.WAIT_TIMEOUT;
                    state = SuperState.Lift.ZERO_UNKNOWN;
                    sinceS = t;
                    rezeroGaveUp = true; // no retry loop: the next REZERO ask or OpMode tries again
                }
            } else {
                state = SuperState.Lift.ZERO_UNKNOWN;
            }
            s.lift = state;
            publish(s, in);
            return;
        }

        // the wanted height
        double want = downM;
        if (!in.forceDown) {
            if (in.upHold && Math.abs(in.robotSpeedMps) <= manualStillMps) {
                want = upM;
            } else if (autoRaise && !Double.isNaN(in.advisedM)) {
                want = in.advisedM;
            }
        }
        want = Math.max(SOFT_LOW_M, Math.min(SOFT_HIGH_M, want));
        if (!Double.isNaN(failedWantM)) {
            // a timed-out move stays given up until the ask changes (no retry loop)
            if (Math.abs(want - failedWantM) <= 1e-9) {
                want = downM;
            } else {
                failedWantM = Double.NaN;
            }
        }
        if (!in.shovelClear) {
            // the shovel is out: hold where it is (it is down by CI-1)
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
        } else {
            state = SuperState.Lift.MOVING;
            if (t - sinceS >= moveTimeoutS - 1e-9 && goalM > downM + atTolM) {
                refusal = Refusal.WAIT_TIMEOUT;
                failedWantM = goalM;
                goalM = downM;
                sinceS = t;
            }
        }
        s.lift = state;
        publish(s, in);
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

    /** The open-loop power ({@link Drive#POWER}). */
    public double power() {
        return power;
    }

    public boolean zeroValid() {
        return zeroValid;
    }

    public long zeroCounts() {
        return zeroCounts;
    }

    /** The height (m), NaN with no zero or a stale reading. */
    public double heightM() {
        return heightM;
    }

    /** Down within the tolerance (the shovel may leave STOW and GATE: CI-1). */
    public boolean down() {
        return zeroValid && state == SuperState.Lift.DOWN;
    }

    public Refusal refusal() {
        return refusal;
    }
}
