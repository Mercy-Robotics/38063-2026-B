package org.firstinspires.ftc.teamcode.queenbee.logic.intake;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Count;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Intake;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.BallCounter;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.IndexerLogic;

/**
 * The intake roller and the visor (concept-H.md 2.2 and 5; proposal/sensors.md "Intake state machine").
 * <ul>
 *   <li>IDLE: visor closed (the default), roller stopped.</li>
 *   <li>INTAKING: the driver holds RB (the driver owns G408) or a routine asks; visor open, roller and indexer forward.
 *       Stops at 4 (G407).</li>
 *   <li>FULL (limitCount 4 or a ball at rest on S1): stop the roller; a 0.2 s intake-only reverse pulse with the visor open
 *       and the indexer held, then close the visor. For NNNN and NNNP the pulse is skipped (the 4th ball is under the roller):
 *       the roller holds at {@link Intake#HOLD_POWER} and the visor closes. Closing waits on roller current and the time since the
 *       last pickup (review G11), up to a 1 s cap. Reopens only when a counted shot brings limitCount under 4.</li>
 *   <li>REJECT (S1 saw an opponent NECTAR or an unclear hue): visor stays open, intake-only reverse at limited power for
 *       {@link Intake#REJECT_SEC} (never "until S1 clears"), indexer held; then the visor closes.</li>
 *   <li>Webcam guard: an opponent NECTAR predicted near the mouth closes the visor first, then stops the intake.</li>
 *   <li>Intake jam: over-current for 0.15 s: reverse 0.25 s and retry; at limitCount 3 or more, FULL instead.</li>
 *   <li>A and X: roller backward (fast, or slow with the visor open). An S1 falling edge then marks the count suspect.</li>
 *   <li>While the FLOWER tool is out it owns the visor and the roller (tool request passed in).</li>
 *   <li>PURGE: during the purge check the visor stays closed and the roller runs forward.</li>
 * </ul>
 * Pure Java. Fill {@link Inputs}, call {@link #update}, read the outputs.
 */
public final class IntakeLogic {
    public enum State {
        IDLE, INTAKING, FULL_PULSE, FULL_CLOSING, FULL, REJECT, JAM_REVERSE, MANUAL_REVERSE, WEBCAM_GUARD, FLOWER_TOOL, PURGE
    }

    /** One loop's inputs. */
    public static final class Inputs {
        /** Driver holds RB, or a routine (corner, LOADING ZONE) asks for the intake. */
        public boolean wantIntake;
        /** A held: roller backward fast. */
        public boolean reverseFast;
        /** X held: roller backward slowly, visor open. */
        public boolean reverseGentle;
        /** S1 typed an entry REJECT this loop. */
        public boolean rejectNow;
        /** Webcam healthy and predicts an opponent NECTAR within about 600 mm of the mouth or a pocket. */
        public boolean webcamOpponentNear;
        /** Roller current (A), NaN if not read. */
        public double rollerCurrentA = Double.NaN;
        /** Intake over-current flag. */
        public boolean overCurrent;
        /** Seconds since the last counted pickup (large if none). */
        public double sinceLastPickupSec = 99.0;
        /** S1 dead (health check): any over-current means FULL. */
        public boolean s1Dead;
        /** The FLOWER tool is out of its stow and owns the visor and roller. */
        public boolean flowerToolActive;
        /** FLOWER tool's visor request while it is active. */
        public VisorHeight flowerVisor = VisorHeight.CLOSED;
        /** FLOWER tool's roller request (the hand-off window or the mouth case). */
        public boolean flowerRoller;
        /** The purge check runs: visor closed, roller forward (sensors.md re-anchor rule 3). */
        public boolean purging;
    }

    private final BallCounter counter;
    private State state = State.IDLE;
    private double stateStartSec;
    private double overCurrentSinceSec = Double.NaN;
    private double roller;
    private VisorHeight visor = VisorHeight.CLOSED;
    private IndexerLogic.IntakeRequest indexerRequest = IndexerLogic.IntakeRequest.NONE;
    private boolean rejectedFlag;
    /** The webcam guard also overrides the driver's RB (safe choice for G408; see README). */
    public static boolean WEBCAM_GUARD_OVERRIDES_DRIVER = true;

    public IntakeLogic(BallCounter counter) {
        this.counter = counter;
    }

    public void update(Inputs in, double nowSec) {
        rejectedFlag = false;
        boolean full = counter.full();

        // Over-current tracking (intake jam).
        if (in.overCurrent) {
            if (Double.isNaN(overCurrentSinceSec)) {
                overCurrentSinceSec = nowSec;
            }
        } else {
            overCurrentSinceSec = Double.NaN;
        }
        boolean jam = !Double.isNaN(overCurrentSinceSec) && nowSec - overCurrentSinceSec >= Intake.JAM_OVERCURRENT_SEC;

        // 1. The FLOWER tool owns the visor and roller while it is out.
        if (in.flowerToolActive) {
            go(State.FLOWER_TOOL, nowSec);
            visor = in.flowerVisor == VisorHeight.OPEN ? VisorHeight.FLOWER : in.flowerVisor;
            roller = in.flowerRoller ? Intake.ROLLER_POWER : 0.0;
            indexerRequest = in.flowerRoller ? IndexerLogic.IntakeRequest.FORWARD : IndexerLogic.IntakeRequest.NONE;
            return;
        }
        if (state == State.FLOWER_TOOL) {
            // The tool stowed with the visor closed: no ball in the mouth, so FULL needs no pulse.
            go(full ? State.FULL : State.IDLE, nowSec);
        }

        // 1b. The purge check: visor closed, roller forward for the whole check (the indexer runs its PURGE state).
        if (in.purging) {
            go(State.PURGE, nowSec);
            visor = VisorHeight.CLOSED;
            roller = Intake.ROLLER_POWER;
            indexerRequest = IndexerLogic.IntakeRequest.NONE;
            return;
        }
        if (state == State.PURGE) {
            go(full ? State.FULL : State.IDLE, nowSec);
        }

        // 2. An S1 reject starts at once and runs its time.
        if (in.rejectNow) {
            go(State.REJECT, nowSec);
            rejectedFlag = true;
        }
        if (state == State.REJECT) {
            visor = VisorHeight.OPEN;
            roller = Intake.REJECT_REVERSE_POWER;
            indexerRequest = IndexerLogic.IntakeRequest.HOLD;
            if (elapsed(nowSec) >= Intake.REJECT_SEC) {
                go(State.IDLE, nowSec);
            } else {
                return;
            }
        }

        // 3. Manual reverse (A fast, X gentle): visor open so the ball can leave.
        if (in.reverseFast || in.reverseGentle) {
            go(State.MANUAL_REVERSE, nowSec);
            visor = VisorHeight.OPEN;
            roller = in.reverseFast ? Intake.ROLLER_REVERSE_POWER : Intake.GENTLE_REVERSE_POWER;
            indexerRequest = IndexerLogic.IntakeRequest.HOLD;
            return;
        }
        if (state == State.MANUAL_REVERSE) {
            go(State.IDLE, nowSec);
        }

        // 4. FULL handling (G407).
        if (in.s1Dead && jam && state == State.INTAKING) {
            counter.forceFull();
            full = true;
        }
        if (state == State.INTAKING && jam && counter.limitCount() >= Count.MAX_BALLS - 1) {
            counter.forceFull();
            full = true;
        }
        if (full) {
            if (state != State.FULL_PULSE && state != State.FULL_CLOSING && state != State.FULL) {
                if (state == State.INTAKING) {
                    go(counter.skipReversePulse() ? State.FULL_CLOSING : State.FULL_PULSE, nowSec);
                } else {
                    go(State.FULL, nowSec);
                }
            }
            switch (state) {
                case FULL_PULSE:
                    visor = VisorHeight.OPEN;
                    roller = Intake.FULL_PULSE_POWER;
                    indexerRequest = IndexerLogic.IntakeRequest.HOLD;
                    if (elapsed(nowSec) >= Intake.FULL_PULSE_SEC) {
                        go(State.FULL_CLOSING, nowSec);
                    }
                    return;
                case FULL_CLOSING: {
                    boolean nnn = counter.skipReversePulse();
                    roller = nnn ? Intake.HOLD_POWER : 0.0;
                    indexerRequest = IndexerLogic.IntakeRequest.HOLD;
                    boolean currentOk = Double.isNaN(in.rollerCurrentA) || in.rollerCurrentA <= Intake.CLOSE_MAX_CURRENT_A;
                    boolean timeOk = in.sinceLastPickupSec >= Intake.CLOSE_AFTER_PICKUP_SEC;
                    if ((currentOk && timeOk) || elapsed(nowSec) >= 1.0) {
                        visor = VisorHeight.CLOSED;
                        go(State.FULL, nowSec);
                    } else {
                        visor = VisorHeight.OPEN;
                    }
                    return;
                }
                default:
                    visor = VisorHeight.CLOSED;
                    roller = counter.skipReversePulse() ? Intake.HOLD_POWER : 0.0;
                    indexerRequest = IndexerLogic.IntakeRequest.NONE;
                    return;
            }
        }
        if (state == State.FULL || state == State.FULL_PULSE || state == State.FULL_CLOSING) {
            go(State.IDLE, nowSec);  // a counted shot brought limitCount under 4
        }

        // 5. Webcam guard: close the visor first, then stop the intake.
        if (in.webcamOpponentNear && (WEBCAM_GUARD_OVERRIDES_DRIVER || !in.wantIntake)) {
            go(State.WEBCAM_GUARD, nowSec);
            visor = VisorHeight.CLOSED;
            roller = elapsed(nowSec) >= QueenBeeConstants.Visor.MOVE_SEC ? 0.0 : roller;
            indexerRequest = IndexerLogic.IntakeRequest.NONE;
            return;
        }

        // 6. Intake jam (under 3 held): reverse briefly, then retry.
        if (state == State.INTAKING && jam) {
            go(State.JAM_REVERSE, nowSec);
        }
        if (state == State.JAM_REVERSE) {
            visor = VisorHeight.OPEN;
            roller = Intake.FULL_PULSE_POWER;
            indexerRequest = IndexerLogic.IntakeRequest.HOLD;
            if (elapsed(nowSec) >= Intake.JAM_REVERSE_SEC) {
                overCurrentSinceSec = Double.NaN;
                go(in.wantIntake ? State.INTAKING : State.IDLE, nowSec);
            }
            return;
        }

        // 7. Intake or idle.
        if (in.wantIntake) {
            go(State.INTAKING, nowSec);
            visor = VisorHeight.OPEN;
            roller = Intake.ROLLER_POWER;
            indexerRequest = IndexerLogic.IntakeRequest.FORWARD;
        } else {
            go(State.IDLE, nowSec);
            visor = VisorHeight.CLOSED;
            roller = 0.0;
            indexerRequest = IndexerLogic.IntakeRequest.NONE;
        }
    }

    private void go(State s, double nowSec) {
        if (state != s) {
            state = s;
            stateStartSec = nowSec;
        }
    }

    private double elapsed(double nowSec) {
        return nowSec - stateStartSec;
    }

    public State state() {
        return state;
    }

    public double rollerPower() {
        return roller;
    }

    public VisorHeight visor() {
        return visor;
    }

    public IndexerLogic.IntakeRequest indexerRequest() {
        return indexerRequest;
    }

    /** True for the loop a reject started (LED orange flash, G408 log). */
    public boolean rejectedThisLoop() {
        return rejectedFlag;
    }

    /** True if the intake runs in reverse (S1 falling edges then mark the count suspect). */
    public boolean reversing() {
        return roller < 0.0;
    }
}
