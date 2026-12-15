package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The ball path from the mouth to the gate (ARCHITECTURE.md 10.2 and 7.2; M5-PLAN.md section 4), adapted from the
 * skeleton's {@code BallCounter}, {@code IndexerLogic}, {@code IntakeLogic}, and {@code PurgeCheck}: EMPTY, COLLECTING,
 * TYPING, STAGING, HOLDING(n), REJECT, JAM_CLEAR.
 * <ul>
 *   <li><b>Counting</b>: an S1 pass is a ball in (two when {@link PassMeter} sees a double pass); the S2 falling edge
 *       during a feed is a ball out (the count authority at the gate); an S2 rising edge with no ball expected is a
 *       ball S1 missed (added UNKNOWN); a shot the fire machine counted by the wheel dip alone ({@link In#dipShot}, S2 saw
 *       no edge) is a ball out too. The count never goes above 4 or below 0, and never below the queue.</li>
 *   <li><b>S2 fault</b> (ARCHITECTURE.md 7.2): the count falls back to S1 passes and wheel dips, and a known count above 0
 *       stands in for the S2 "ball staged" bit (S2 can no longer say).</li>
 *   <li><b>Typing</b>: S1 types only, by the majority vote over the pass; the lane slows to {@link #typeSpeedFrac}
 *       while a pass is open (TYPING); a pass that ends UNKNOWN takes a <b>second sample at P1</b> (the ball at rest on
 *       S1) when the lane is stopped.</li>
 *   <li><b>Reject</b> (G408): an opponent NECTAR at the mouth reverses the intake only, for {@link #rejectS} (never
 *       "until S1 clears"), and asks the shovel for GATE; the ball leaves the queue at the mouth.</li>
 *   <li><b>Full</b> (G407): at 4 held (or an UNKNOWN count, which acts as 4) the intake stops and the machine asks the
 *       shovel for GATE (the mouth closed: the visor's old job, G3).</li>
 *   <li><b>The unknown-count purge check</b>: with the count UNKNOWN and COLLECT asked, the lane runs forward for
 *       {@link #purgeS}; no S1 pass, no S2 edge, S2 clear, and no over-current proves the robot empty (count 0,
 *       known); anything else leaves it UNKNOWN.</li>
 * </ul>
 * Every wait has a timeout ({@code WaitsHaveTimeoutsTest}). Pure, preallocated; writes the index fields of
 * {@link SuperState}.
 */
@PortedFrom("skeleton:logic/indexer/BallCounter.java")
public final class IndexMachine {
    /** One loop's inputs (filled by {@link Superstructure}; preallocated). */
    public static final class In {
        public double tS;
        /** COLLECT is the goal and the mouth is open (the shovel at STOW). */
        public boolean collect;
        /** The intake may run (not EH-stale, not disabled, no jam hold). */
        public boolean intakeOk = true;
        public boolean indexerOk = true;
        public boolean s1PassStart;
        public boolean s1PassEnd;
        public boolean s1Present;
        public boolean freshSample;
        public BallType sampleType = BallType.UNKNOWN;
        public BallType vote = BallType.UNKNOWN;
        public boolean s2Rising;
        public boolean s2Falling;
        public boolean s2Blocked;
        /** The lane roller's encoder (counts); NaN when stale. */
        public double rollerTicks = Double.NaN;
        /** The gate crank is turning a feed (the S2 falling edge is a shot). */
        public boolean feeding;
        public boolean overCurrent;
        /** A hold: A (roller back), X (gentle back), Y (indexer back). */
        public boolean reverseRoller;
        public boolean gentleReverse;
        public boolean reverseIndexer;
        /** A JamWatch on the intake or indexer is clearing. */
        public boolean jamClearing;
        /** The INIT count entry (0 to 4) or {@code Requests.NO_COUNT_ENTRY}. */
        public int countEntry = -1;
        /** S2 is faulted: the count caps lower ({@link S2Health#cap}). */
        public int countCap = BallQueue.CAPACITY;
        /** The fire machine counted a shot by the wheel dip alone last loop: the head leaves the queue. */
        public boolean dipShot;
        /** S2 is faulted: the count falls back to S1 passes and wheel dips. */
        public boolean s2Fault;
    }

    // ------------------------------------------------------------------------------------------- tunables
    public double intakePower = 1.0;
    public double intakeReversePower = -0.8;
    public double gentleReversePower = -0.4;
    public double rejectReversePower = -0.45;
    public double rejectS = 0.5;
    public double indexerForwardPower = 0.9;
    public double indexerReversePower = -0.6;
    /** The lane's speed while a pass is open (fraction of forward) [TUNE]. */
    public double typeSpeedFrac = 0.5;
    /** The lane keeps packing this long after a pass end (s) [TUNE]. */
    public double packS = 0.3;
    /** STAGING gives up after this (s) [TUNE]. */
    public double stageTimeoutS = 1.5;
    /** The purge check's length (s) [TUNE]. */
    public double purgeS = 1.0;
    /** The purge check skips this start-up time for the over-current (s). */
    public double purgeSkipS = 0.15;

    public final PassMeter pass = new PassMeter();
    private int[] slots;

    private SuperState.Index state = SuperState.Index.EMPTY;
    private double stateSinceS;
    private double rejectUntilS = Double.NaN;
    private double packUntilS = Double.NaN;
    private double purgeStartS = Double.NaN;
    private boolean purgeDirty;
    private boolean stageTimedOut;
    private boolean ballIn;
    private boolean ballOut;
    private boolean missedS1;
    private BallType outType = BallType.UNKNOWN;
    private double intakeOut;
    private double indexerOut;
    private boolean askGate;
    private boolean reverseSeen;

    /** The bound tunables ({@code QbTuning.Intake}, {@code Indexer}, {@code Index}); two are a CORE handoff. */
    private static final String[] NAMES = {
            "Intake.ROLLER_POWER", "Intake.ROLLER_REVERSE_POWER", "Intake.GENTLE_REVERSE_POWER",
            "Intake.REJECT_REVERSE_POWER", "Intake.REJECT_SEC", "Indexer.FORWARD_POWER", "Indexer.REVERSE_POWER",
            "Index.TYPE_SPEED", "Index.PURGE_CHECK_S", "Indexer.PURGE_CURRENT_SKIP_SEC", "Index.PACK_S",
            "Index.STAGE_TIMEOUT_S"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
        pass.bind(v);
    }

    public void fill(TuningView v) {
        pass.fill(v);
        if (slots == null || v == null) {
            return;
        }
        intakePower = Superstructure.read(v, slots[0], intakePower);
        intakeReversePower = Superstructure.read(v, slots[1], intakeReversePower);
        gentleReversePower = Superstructure.read(v, slots[2], gentleReversePower);
        rejectReversePower = Superstructure.read(v, slots[3], rejectReversePower);
        rejectS = Superstructure.read(v, slots[4], rejectS);
        indexerForwardPower = Superstructure.read(v, slots[5], indexerForwardPower);
        indexerReversePower = Superstructure.read(v, slots[6], indexerReversePower);
        typeSpeedFrac = Superstructure.read(v, slots[7], typeSpeedFrac);
        purgeS = Superstructure.read(v, slots[8], purgeS);
        purgeSkipS = Superstructure.read(v, slots[9], purgeSkipS);
        packS = Superstructure.read(v, slots[10], packS);
        stageTimeoutS = Superstructure.read(v, slots[11], stageTimeoutS);
    }

    /** A new OpMode (INIT): nothing known. */
    public void reset(SuperState s) {
        state = SuperState.Index.EMPTY;
        stateSinceS = 0.0;
        rejectUntilS = Double.NaN;
        packUntilS = Double.NaN;
        purgeStartS = Double.NaN;
        purgeDirty = false;
        pass.reset();
        s.index = state;
        s.heldCount = 0;
        s.countKnown = false;
        s.queue.clear();
    }

    /** One loop. Writes {@code s.index}, the count, the queue, and {@code s.ballStaged}. */
    public void update(In in, SuperState s) {
        ballIn = false;
        ballOut = false;
        missedS1 = false;
        outType = BallType.UNKNOWN;
        askGate = false;
        stageTimedOut = false;
        double t = in.tS;

        // the INIT entry (or an AUTO hand-off): the count is known from here
        if (in.countEntry >= 0) {
            s.queue.fillUnknown(in.countEntry, t, BallQueue.Source.DRIVER);
            s.heldCount = s.queue.size();
            s.countKnown = true;
            purgeStartS = Double.NaN;
        }

        boolean reversing = in.reverseRoller || in.gentleReverse || in.reverseIndexer;
        // ---- S1 passes
        if (in.s1PassStart) {
            pass.onStart(in.rollerTicks);
            reverseSeen = reversing;
            if (!reversing && s.countKnown && s.heldCount < in.countCap) {
                s.queue.addAtMouth(BallType.UNKNOWN, t, BallQueue.Source.S1);
                s.heldCount = Math.min(BallQueue.CAPACITY, s.heldCount + 1);
                ballIn = true;
            }
            purgeDirty = true;
        }
        if (in.s1PassEnd) {
            BallType v = in.vote;
            boolean dbl = pass.onEnd(in.rollerTicks, v);
            if (reversing || reverseSeen) {
                // a ball left backward through the mouth
                if (s.countKnown && s.heldCount > 0) {
                    s.queue.removeAtMouth();
                    s.heldCount--;
                }
            } else if (s.countKnown && s.queue.size() > 0) {
                s.queue.setType(s.queue.size() - 1, v);
                if (dbl && s.heldCount < in.countCap) {
                    s.queue.addAtMouth(v, t, BallQueue.Source.S1);
                    s.heldCount = Math.min(BallQueue.CAPACITY, s.heldCount + 1);
                    ballIn = true;
                }
                if (v == BallType.OPPONENT_NECTAR) {
                    rejectUntilS = t + rejectS;
                    s.queue.removeAtMouth();
                    s.heldCount = Math.max(0, s.heldCount - 1);
                }
            }
            reverseSeen = false;
            packUntilS = t + packS;
        }
        // the second sample at P1: a ball at rest on S1, still UNKNOWN
        if (!pass.open() && in.s1Present && in.freshSample && s.queue.size() > 0
                && s.queue.type(s.queue.size() - 1) == BallType.UNKNOWN && in.sampleType != BallType.UNKNOWN) {
            s.queue.setType(s.queue.size() - 1, in.sampleType);
            if (in.sampleType == BallType.OPPONENT_NECTAR) {
                rejectUntilS = t + rejectS;
                s.queue.removeAtMouth();
                s.heldCount = Math.max(0, s.heldCount - 1);
            }
        }

        // ---- S2: out during a feed, a missed S1 otherwise
        if (in.s2Falling && in.feeding) {
            purgeDirty = true;
            if (s.countKnown) {
                BallType h = s.queue.removeHead();
                outType = h == null ? BallType.UNKNOWN : h;
                s.heldCount = Math.max(0, s.heldCount - 1);
            }
            ballOut = true;
        }
        if (in.dipShot && !ballOut) {
            // counted by the wheel dip alone (S2 saw no edge): the head left all the same
            if (s.countKnown && s.heldCount > 0) {
                BallType h = s.queue.removeHead();
                outType = h == null ? BallType.UNKNOWN : h;
                s.heldCount = Math.max(0, s.heldCount - 1);
            }
            ballOut = true;
        }
        if (in.s2Rising) {
            purgeDirty = true;
            if (s.countKnown && s.heldCount == 0) {
                s.queue.addAtMouth(BallType.UNKNOWN, t, BallQueue.Source.S1);
                s.heldCount = 1;
                missedS1 = true;
            }
        }
        if (s.countKnown && s.heldCount < s.queue.size()) {
            s.heldCount = s.queue.size();
        }
        // under an S2 fault the fallback count stands in for the staged bit (a gate turn on an empty lane is harmless)
        s.ballStaged = in.s2Fault ? s.countKnown && s.heldCount > 0 : in.s2Blocked;

        // ---- the purge check (count UNKNOWN, COLLECT asked)
        boolean purging = false;
        if (!s.countKnown && in.collect && in.intakeOk && in.indexerOk && !reversing) {
            if (Double.isNaN(purgeStartS)) {
                purgeStartS = t;
                purgeDirty = false;
            }
            if (in.s2Blocked || (in.overCurrent && t - purgeStartS >= purgeSkipS)) {
                purgeDirty = true;
            }
            if (t - purgeStartS >= purgeS) {
                if (!purgeDirty) {
                    s.queue.clear();
                    s.heldCount = 0;
                    s.countKnown = true;
                }
                purgeStartS = Double.NaN;
            }
            purging = !Double.isNaN(purgeStartS);
        } else if (!s.countKnown) {
            purgeStartS = Double.NaN;
        }

        // ---- state and powers
        int limit = s.limitCount();
        boolean full = limit >= in.countCap;
        boolean rejecting = !Double.isNaN(rejectUntilS) && t < rejectUntilS;
        SuperState.Index next;
        intakeOut = 0.0;
        indexerOut = 0.0;
        if (in.jamClearing) {
            next = SuperState.Index.JAM_CLEAR;
        } else if (rejecting) {
            next = SuperState.Index.REJECT;
            intakeOut = rejectReversePower;
            askGate = true;
        } else if (reversing) {
            next = s.heldCount > 0 ? SuperState.Index.HOLDING : SuperState.Index.EMPTY;
            intakeOut = in.reverseRoller ? intakeReversePower : (in.gentleReverse ? gentleReversePower : 0.0);
            indexerOut = in.reverseIndexer ? indexerReversePower : (in.gentleReverse ? gentleReversePower : 0.0);
        } else if (purging) {
            next = SuperState.Index.COLLECTING;
            intakeOut = intakePower;
            indexerOut = indexerForwardPower;
        } else if (pass.open()) {
            next = SuperState.Index.TYPING;
            intakeOut = in.collect && !full ? intakePower : 0.0;
            indexerOut = indexerForwardPower * typeSpeedFrac;
        } else if (s.countKnown && s.heldCount > 0 && !in.s2Blocked && !in.feeding) {
            next = SuperState.Index.STAGING;
            if (state != SuperState.Index.STAGING) {
                stateSinceS = t;
            }
            if (t - stateSinceS < stageTimeoutS) {
                indexerOut = indexerForwardPower;
            } else {
                stageTimedOut = true;
            }
            intakeOut = in.collect && !full ? intakePower : 0.0;
        } else if (in.collect && !full) {
            next = SuperState.Index.COLLECTING;
            intakeOut = intakePower;
            boolean packing = !Double.isNaN(packUntilS) && t < packUntilS;
            indexerOut = !in.s2Blocked || packing ? indexerForwardPower : 0.0;
        } else if (s.heldCount > 0 || !s.countKnown) {
            next = SuperState.Index.HOLDING;
        } else {
            next = SuperState.Index.EMPTY;
        }
        if (full && s.heldCount > 0) {
            askGate = true;
        }
        if (in.feeding) {
            indexerOut = indexerForwardPower;
        }
        if (!in.intakeOk) {
            intakeOut = 0.0;
        }
        if (!in.indexerOk) {
            indexerOut = 0.0;
        }
        if (next != state && next != SuperState.Index.STAGING) {
            stateSinceS = t;
        }
        state = next;
        s.index = state;
    }

    public SuperState.Index state() {
        return state;
    }

    public double intakePower() {
        return intakeOut;
    }

    public double indexerPower() {
        return indexerOut;
    }

    /** 4 held, an UNKNOWN count with balls, or a reject: the shovel should close the mouth (GATE). */
    public boolean askGate() {
        return askGate;
    }

    public boolean ballEntered() {
        return ballIn;
    }

    /** A ball left through the gate this loop (S2 falling during a feed). */
    public boolean ballOut() {
        return ballOut;
    }

    public BallType outType() {
        return outType;
    }

    /** S2 rose with no ball expected: S1 missed one. */
    public boolean missedS1() {
        return missedS1;
    }

    /** STAGING ran out of time with S2 still clear (an S2 health input). */
    public boolean stageTimedOut() {
        return stageTimedOut;
    }

    public boolean purging() {
        return !Double.isNaN(purgeStartS);
    }
}
