package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;

/**
 * The ball path from the mouth to the gate, and the ball count.
 * <ul>
 * <li>In: an S1 pass is one ball, or more as {@link PassMeter} measures it, counted while the pass is still open. Out: S2 falls during a feed, or the wheel dips
 * with no S2 edge ({@link In#dipShot}). S2 rising with nothing expected is a ball that S1 missed. The count stays in 0
 * to 4 and never below the queue.</li>
 * <li>S2 fault: S1 passes and wheel dips count, and a known count above 0 stands in for "ball staged".</li>
 * <li>S1 types a ball by majority vote over its pass, with the lane slowed; a ball at rest on S1 that is still UNKNOWN
 * gets a second look.</li>
 * <li>An opponent NECTAR reverses the intake for {@link #rejectS} (G408). The ball that takes the last place reverses
 * the roller for {@link #spitS}: it has left the roller when S1 first sees it, and a follower has not (G407).</li>
 * <li>The balls have holes, so a clear S2 does not prove an empty gate: after {@link #holeS} of measured forward lane
 * travel with balls counted, one is staged all the same. {@link #unseenTries} gate turns on it with nothing out make the count
 * unknown.</li>
 * <li>{@link #emptyTurns} such turns with no sign of a ball at all, across the purges between them, clear the count
 * to 0: the lane really moved in each, neither S1 nor S2 showed anything, and the wheel never dipped.</li>
 * <li>Unknown count: a COLLECT, or by itself with balls counted, first runs the lane back and then forward for
 * {@link #purgeS}. With nothing counted a quiet S2 means empty; a count above 0 it never takes away, because a ball
 * stuck short of the gate, or one the purge did not turn far enough, looks the same.</li>
 * <li>One gate turn counts at most one ball out: the lane runs all turn long, and the next ball shows S2 its holes.</li>
 * </ul>
 */
public final class IndexMachine {
    public static final class In {
        public double tS;
        /** COLLECT is the goal and the mouth is open. */
        public boolean collect;
        /** Not stale, not disabled, and no jam hold. */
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
        /** Lane roller travel (counts); NaN when stale. */
        public double rollerTicks = Double.NaN;
        /** The gate crank is turning a feed. */
        public boolean feeding;
        public boolean overCurrent;
        /** The holds: A, X, and Y. */
        public boolean reverseRoller;
        public boolean gentleReverse;
        public boolean reverseIndexer;
        /** A jam burst on the intake or the indexer. */
        public boolean jamClearing;
        public int countEntry = -1;
        public int countCap = BallQueue.CAPACITY;
        /** The fire machine counted a shot by the wheel dip alone last loop. */
        public boolean dipShot;
        public boolean s2Fault;
    }

    public double intakePower = 1.0;
    public double intakeReversePower = -0.8;
    public double gentleReversePower = -0.4;
    public double rejectReversePower = -0.45;
    public double rejectS = 0.5;
    /** The roller runs back this long once S1 sees the ball that fills the robot (s). MEASURE */
    public double spitS = 0.3;
    public double indexerForwardPower = 1.0; // the motor limit (IndexerOutputs) sets the real power
    public double indexerReversePower = -0.4;
    /** Lane speed while a pass is open (fraction of forward). */
    public double typeSpeedFrac = 0.36;
    /** The lane keeps packing this long after a pass (s). */
    public double packS = 0.3;
    /** STAGING stops the lane after this (s). */
    public double stageTimeoutS = 1.5;
    /** The purge check's length (s). */
    public double purgeS = 1.0;
    /** The purge check ignores the over-current for this start-up time (s). */
    public double purgeSkipS = 0.25;
    /** This much forward lane travel (s at the motor's free speed) with S2 clear brings the front ball to the gate. */
    public double holeS = 0.35;
    /** A lane slower than this share of its command is wedged, not driving: its travel does not count. */
    public double movingShare = 0.15;
    /** The lane motor's free speed (counts/s). */
    public double laneFreeTicksPerS = new Indexer(null).freeCountsPerS;
    /** The purge first turns the lane back this long, so that a hole leaves the beam (s). */
    public double purgeBackS = 0.06;
    /** Gate turns on an unseen ball with nothing out before the count is unknown. */
    public int unseenTries = 2;
    /** Gate turns in a row with no sign of a ball before a count that is too high is cleared. MEASURE */
    public int emptyTurns = 4;
    /** A turn counts as empty only with this much measured lane travel in it (s at free speed). */
    public double turnTravelS = 0.1;

    public final PassMeter pass = new PassMeter();
    private static final String[] NAMES = {"Intake.ROLLER_POWER", "Indexer.FORWARD_POWER"};
    private final Tunables tunables = new Tunables(NAMES);

    private SuperState.Index state = SuperState.Index.EMPTY;
    private double stateSinceS;
    private double rejectUntilS = Double.NaN;
    private double spitUntilS = Double.NaN;
    /** The balls the open S1 pass has added to the count. */
    private int passCounted;
    private double packUntilS = Double.NaN;
    private double purgeStartS = Double.NaN;
    private boolean purgeDirty;
    private boolean ballIn;
    private boolean ballOut;
    private double intakeOut;
    private double indexerOut;
    private boolean reverseSeen;
    private double lastS = Double.NaN;
    /** The lane's measured forward travel with S2 clear (s at free speed). */
    private double clearRunS;
    private double lastTicks = Double.NaN;
    private boolean unseenAtGate;
    private boolean wasFeeding;
    private boolean fedUnseen;
    private boolean fedOut;
    private int unseenMisses;
    private int quietTurns;
    private boolean turnQuiet;
    private double turnRunS;


    public void fill(TuningView v) {
        pass.fill(v);
        if (tunables.use(v)) {
            intakePower = tunables.get(0, intakePower);
            indexerForwardPower = tunables.get(1, indexerForwardPower);
        }
    }

    public void reset(SuperState s) {
        state = SuperState.Index.EMPTY;
        stateSinceS = 0.0;
        rejectUntilS = Double.NaN;
        spitUntilS = Double.NaN;
        passCounted = 0;
        packUntilS = Double.NaN;
        purgeStartS = Double.NaN;
        purgeDirty = false;
        lastS = Double.NaN;
        clearRunS = 0.0;
        lastTicks = Double.NaN;
        unseenAtGate = false;
        wasFeeding = false;
        fedUnseen = false;
        unseenMisses = 0;
        quietTurns = 0;
        pass.reset();
        s.index = state;
        s.heldCount = 0;
        s.countKnown = false;
        s.queue.clear();
    }

    public void update(In in, SuperState s) {
        ballIn = false;
        ballOut = false;
        double t = in.tS;

        // the driver's INIT entry
        if (in.countEntry >= 0) {
            s.queue.fillUnknown(in.countEntry, t, BallQueue.Source.DRIVER);
            s.heldCount = s.queue.size();
            s.countKnown = true;
            purgeStartS = Double.NaN;
        }

        boolean reversing = in.reverseRoller || in.gentleReverse || in.reverseIndexer;
        if (in.s1PassStart) {
            pass.onStart(in.rollerTicks);
            reverseSeen = reversing;
            passCounted = 0;
            if (!reversing) {
                countAtS1(in, s, 1, BallType.UNKNOWN, t);
            }
            purgeDirty = true;
        } else if (pass.open() && !in.s1PassEnd && in.collect && !reversing && !reverseSeen) { // a train needs the intake
            countAtS1(in, s, pass.balls(in.rollerTicks, BallType.UNKNOWN), BallType.UNKNOWN, t);
        }
        if (in.s1PassEnd) {
            BallType v = in.vote;
            int balls = pass.onEnd(in.rollerTicks, v);
            if (reversing || reverseSeen) {
                // a ball left backward through the mouth
                if (s.countKnown && s.heldCount > 0) {
                    s.queue.removeAtMouth();
                    s.heldCount--;
                }
            } else if (s.countKnown && s.queue.size() > 0) {
                countAtS1(in, s, balls, v, t);
                for (int i = Math.max(0, s.queue.size() - Math.max(1, passCounted)); i < s.queue.size(); i++) {
                    s.queue.setType(i, v);
                }
                if (v == BallType.OPPONENT_NECTAR) {
                    reject(s, t);
                }
            }
            reverseSeen = false;
            packUntilS = t + packS;
        }
        // the second look: a ball at rest on S1, still UNKNOWN
        if (!pass.open() && in.s1Present && in.freshSample && s.queue.size() > 0
                && s.queue.type(s.queue.size() - 1) == BallType.UNKNOWN && in.sampleType != BallType.UNKNOWN) {
            s.queue.setType(s.queue.size() - 1, in.sampleType);
            if (in.sampleType == BallType.OPPONENT_NECTAR) {
                reject(s, t);
            }
        }

        if (in.feeding && !wasFeeding) {
            fedUnseen = unseenAtGate;
            fedOut = false;
            turnQuiet = true;
            turnRunS = 0.0;
        }
        if (in.s2Falling && in.feeding && !fedOut) {
            purgeDirty = true;
            if (s.countKnown) {
                s.queue.removeHead();
                s.heldCount = Math.max(0, s.heldCount - 1);
            }
            ballOut = true;
        }
        if (in.dipShot && !ballOut) {
            if (s.countKnown && s.heldCount > 0) {
                s.queue.removeHead();
                s.heldCount--;
            }
            ballOut = true;
        }
        if (in.s2Rising) {
            purgeDirty = true;
        }
        // a ball that nothing counted: S2 rises, or still shows it when the turn ends (in a turn, holes make S2 rise)
        if (!in.feeding && (in.s2Rising || wasFeeding && in.s2Blocked) && s.countKnown && s.heldCount == 0) {
            s.queue.addAtMouth(BallType.UNKNOWN, t, BallQueue.Source.S1);
            s.heldCount = 1;
        }
        if (s.countKnown && s.heldCount < s.queue.size()) {
            s.heldCount = s.queue.size();
        }
        watchHole(in, s, t);
        // an S2 fault: the count stands in for the staged bit (a gate turn on an empty lane is harmless)
        s.ballStaged = in.s2Fault ? s.countKnown && s.heldCount > 0 : in.s2Blocked || unseenAtGate;
        if (!s.countKnown && s.heldCount > 0 && in.s2Blocked) {
            s.countKnown = true;
        }

        // the purge check
        boolean purging = false;
        if (!s.countKnown && (in.collect || s.heldCount > 0) && in.intakeOk && in.indexerOk && !reversing) {
            if (Double.isNaN(purgeStartS)) {
                purgeStartS = t;
                purgeDirty = false;
            }
            if (in.s2Blocked || (in.overCurrent && t - purgeStartS >= purgeSkipS)) {
                purgeDirty = true;
            }
            if (t - purgeStartS >= purgeS) {
                if (!purgeDirty) {
                    s.countKnown = true; // 0 with nothing counted, else the old count
                }
                purgeStartS = Double.NaN;
            }
            purging = !Double.isNaN(purgeStartS);
        } else if (!s.countKnown) {
            purgeStartS = Double.NaN;
        }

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
        } else if (reversing) {
            next = s.heldCount > 0 ? SuperState.Index.HOLDING : SuperState.Index.EMPTY;
            intakeOut = in.reverseRoller ? intakeReversePower : (in.gentleReverse ? gentleReversePower : 0.0);
            indexerOut = in.reverseIndexer ? indexerReversePower : (in.gentleReverse ? gentleReversePower : 0.0);
        } else if (purging) {
            next = SuperState.Index.COLLECTING;
            intakeOut = in.collect ? intakePower : 0.0;
            indexerOut = t - purgeStartS < purgeBackS ? indexerReversePower : indexerForwardPower;
        } else if (pass.open()) {
            next = SuperState.Index.TYPING;
            intakeOut = in.collect && !full ? intakePower : 0.0;
            indexerOut = indexerForwardPower * typeSpeedFrac;
        } else if (s.countKnown && s.heldCount > 0 && !in.s2Blocked && !unseenAtGate && !in.feeding
                && in.indexerOk) {
            next = SuperState.Index.STAGING;
            if (state != SuperState.Index.STAGING) {
                stateSinceS = t;
            }
            if (t - stateSinceS < stageTimeoutS) {
                indexerOut = indexerForwardPower;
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
        if (in.feeding) {
            indexerOut = indexerForwardPower;
        }
        if (t < spitUntilS && !in.jamClearing && !rejecting && !reversing) {
            intakeOut = intakeReversePower;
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

    /** A ball can rest at the gate with a hole on the beam: the lane's drive says it is there. */
    private void watchHole(In in, SuperState s, double t) {
        double dt = t - lastS;
        lastS = t;
        // NaN without an encoder or a hub: no travel is proven, so no ball is taken to be there
        double moved = in.rollerTicks - lastTicks;
        lastTicks = in.rollerTicks;
        if (in.s2Rising || ballOut) {
            unseenMisses = 0;
        }
        fedOut |= ballOut;
        // any sign of a ball, in a turn or between turns; a dead beam or a driver's entry proves nothing either
        if (ballOut || ballIn || in.s2Rising || in.s2Falling || in.s2Blocked || in.s1PassStart || in.s1PassEnd
                || in.s1Present || in.s2Fault || in.countEntry >= 0) {
            quietTurns = 0;
            turnQuiet = false;
        }
        // a wedged lane, a jump in the counts, and no encoder are not travel
        boolean driven = indexerOut > 0.0 && moved >= movingShare * indexerOut * laneFreeTicksPerS * dt // last loop's
                && moved <= 2.0 * laneFreeTicksPerS * dt; // power
        if (in.feeding && driven) {
            turnRunS += moved / laneFreeTicksPerS;
        }
        if (wasFeeding && !in.feeding) { // the dip's count comes in this first loop after the turn
            if (fedUnseen && !fedOut && !in.s2Fault && s.countKnown) {
                if (turnQuiet && turnRunS >= turnTravelS && ++quietTurns >= emptyTurns) {
                    quietTurns = 0;
                    unseenMisses = 0;
                    s.queue.clear(); // the count was too high: the lane is empty
                    s.heldCount = 0;
                } else if (++unseenMisses >= unseenTries) {
                    unseenMisses = 0;
                    s.countKnown = false; // nothing left: the purge turns the lane back and looks again
                }
            }
        }
        wasFeeding = in.feeding;
        if (in.s2Blocked || in.feeding || ballIn || !s.countKnown || s.heldCount == 0
                || in.reverseRoller || in.gentleReverse || in.reverseIndexer || in.jamClearing) {
            clearRunS = 0.0;
        } else if (driven) {
            clearRunS += moved / laneFreeTicksPerS;
        }
        unseenAtGate = clearRunS >= holeS - 1e-9;
    }

    /** Brings the open pass's count up to {@code balls}; the ball that fills the robot reverses the roller. */
    private void countAtS1(In in, SuperState s, int balls, BallType type, double t) {
        while (s.countKnown && passCounted < balls && s.heldCount < in.countCap) {
            s.queue.addAtMouth(type, t, BallQueue.Source.S1);
            s.heldCount = Math.min(BallQueue.CAPACITY, s.heldCount + 1);
            passCounted++;
            ballIn = true;
            if (s.heldCount >= in.countCap) {
                spitUntilS = t + spitS;
            }
        }
    }

    private void reject(SuperState s, double t) {
        rejectUntilS = t + rejectS;
        s.queue.removeAtMouth();
        s.heldCount = Math.max(0, s.heldCount - 1);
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

    public boolean ballEntered() {
        return ballIn;
    }

    public boolean ballOut() {
        return ballOut;
    }

    /** A ball is taken to be at the gate although S2 is clear. */
    public boolean unseenAtGate() {
        return unseenAtGate;
    }
}
