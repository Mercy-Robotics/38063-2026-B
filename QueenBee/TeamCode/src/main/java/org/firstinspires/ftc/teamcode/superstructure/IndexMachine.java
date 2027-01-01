package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The ball path from the mouth to the gate, and the ball count.
 * <ul>
 * <li>In: an S1 pass is one ball, or two when {@link PassMeter} says so. Out: S2 falls during a feed, or the wheel dips
 * with no S2 edge ({@link In#dipShot}). S2 rising with nothing expected is a ball that S1 missed. The count stays in 0
 * to 4 and never below the queue.</li>
 * <li>S2 fault: S1 passes and wheel dips count, and a known count above 0 stands in for "ball staged".</li>
 * <li>S1 types a ball by majority vote over its pass, with the lane slowed; a ball at rest on S1 that is still UNKNOWN
 * gets a second look.</li>
 * <li>An opponent NECTAR reverses the intake for {@link #rejectS} (G408). At 4 held the intake stops (G407).</li>
 * <li>Unknown count: a COLLECT first runs the lane for {@link #purgeS}. If nothing shows, the robot is empty.</li>
 * </ul>
 * <li>The balls have holes, so a clear S2 does not prove an empty gate: after {@link #holeS} of forward lane drive with
 * balls counted, one is staged all the same. {@link #unseenTries} gate turns on it with nothing out make the count
 * unknown.</li>
 * <li>Unknown count: a COLLECT, or by itself with balls counted, first runs the lane back and then forward for
 * {@link #purgeS}. If S2 sees nothing, the robot is empty.</li>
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
        /** Intake roller travel (counts); NaN when stale. */
        public double intakeTicks = Double.NaN;
        /** The gate crank is turning a feed. */
        public boolean feeding;
        /** A volley is about to fire or goes on: the roller must be at speed before the gate lets a ball by. */
        public boolean spinUp;
        public boolean overCurrent;
        /** The holds: A, X, and Y. */
        public boolean reverseRoller;
        public boolean gentleReverse;
        public boolean reverseIndexer;
        /** A jam burst on the intake or the indexer. */
        public boolean jamClearing;
        public int countEntry = -1;
        /** AUTO: the pre-loads can only be POLLEN. */
        public boolean entryPollen;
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
    public double indexerForwardPower = 1.0; // the motor limit (IndexerOutputs) sets the real power
    public double indexerReversePower = -0.4;
    /** Lane speed while a pass is open (fraction of forward). */
    public double typeSpeedFrac = 0.36;
    /** The lane keeps packing this long after a pass (s). */
    public double packS = 0.3;
    /** STAGING runs the intake too after this (s). */
    public double throatS = 0.15;
    /** STAGING stops the lane after this (s). */
    public double stageTimeoutS = 1.5;
    /** The roller runs backward this long once the robot is full: a ball that touches the last one is in its grip already. */
    public double spitS = 0.25;
    /** The roller goes on this long after collecting ends, so a ball in the throat comes to S1 and is counted (s). */
    public double throatClearS = 0.4;
    /** The purge check's length (s). */
    public double purgeS = 1.0;
    /** The purge check ignores the over-current for this start-up time (s). */
    public double purgeSkipS = 0.25;
    /** This much forward lane drive (s at full power) with S2 clear brings the front ball to the gate. */
    public double holeS = 0.35;
    /** S2 moving again this soon after a fall is the same ball's next hole (s). A gate turn takes far longer. */
    public double sameBallS = 0.06;
    /** The purge first turns the lane back this long, so that a hole leaves the beam (s). */
    public double purgeBackS = 0.06;
    /** Gate turns on an unseen ball with nothing out before the count is unknown. */
    public int unseenTries = 2;

    /** S1 and S2 both blocked this long: the balls between them are at rest (s). */
    private static final double PACKED_S = 0.1;
    /** The balls from the gate to S1 then. */
    private static final int PACKED_POLLEN = 4;
    private static final int PACKED_NECTAR = 3;
    /** Balls counted so far in the open pass. */
    private int passBalls;
    /** With a ball aboard the next ones come in slower, so S1 sees each one; the last that fits slower still. */
    public double nextBallPower = 0.4;
    public double lastBallPower = 0.25;

    /** The last ball that fits is counted this early, so the intake stops before one too many. */
    public double lastBallFrac = 0.8;

    public final PassMeter pass = new PassMeter();
    private static final String[] NAMES = {"Intake.ROLLER_POWER", "Indexer.FORWARD_POWER"};
    private final Tunables tunables = new Tunables(NAMES);

    private SuperState.Index state = SuperState.Index.EMPTY;
    private double stateSinceS;
    private double rejectUntilS = Double.NaN;
    private double packUntilS = Double.NaN;
    private double purgeStartS = Double.NaN;
    private boolean purgeDirty;
    private boolean ballIn;
    private boolean ballOut;
    private double intakeOut;
    private double indexerOut;
    private boolean reverseSeen;
    private double lastS = Double.NaN;
    /** The lane's forward drive with S2 clear (power x s). */
    private double clearRunS;
    private boolean unseenAtGate;
    private double fellS = Double.NaN;
    private boolean wasFeeding;
    /** When the last feed ran, until its outcome is judged; NaN after. */
    private double feedS = Double.NaN;
    private boolean fedUnseen;
    private boolean fedOut;
    private int unseenMisses;
    private boolean laneSlipped;
    private double packedSinceS;
    private double spitUntilS = Double.NaN;
    /** One short of full, the roller waits this long: a fourth ball can already lie in the mouth, where no sensor sees it, and a fifth behind it (s). */
    public double rowHoldS = Double.parseDouble(System.getProperty("rowHold", "0.4"));
    private double holdUntilS = Double.NaN;
    private double collectS = Double.NaN;
    private boolean wasFull = true;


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
        packUntilS = Double.NaN;
        purgeStartS = Double.NaN;
        packedSinceS = Double.NaN;
        spitUntilS = Double.NaN;
        holdUntilS = Double.NaN;
        collectS = Double.NaN;
        wasFull = true;
        purgeDirty = false;
        lastS = Double.NaN;
        clearRunS = 0.0;
        unseenAtGate = false;
        fellS = Double.NaN;
        wasFeeding = false;
        feedS = Double.NaN;
        fedUnseen = false;
        unseenMisses = 0;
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
            s.queue.clear();
            for (int i = 0; i < in.countEntry && i < BallQueue.CAPACITY; i++) {
                s.queue.addAtMouth(in.entryPollen ? BallType.POLLEN : BallType.UNKNOWN, t, BallQueue.Source.DRIVER);
            }
            s.heldCount = s.queue.size();
            s.countKnown = true;
            purgeStartS = Double.NaN;
        }

        boolean reversing = in.reverseRoller || in.gentleReverse || in.reverseIndexer;
        pass.nextBallFrac = s.heldCount >= in.countCap - 1 ? lastBallFrac : 0.5;
        if (in.s1PassStart && !reversing && !reverseSeen && pass.resume(in.rollerTicks, in.intakeTicks)) {
            purgeDirty = true; // the same ball, seen again past one of its holes
        } else if (in.s1PassStart) {
            pass.onStart(in.rollerTicks, in.intakeTicks);
            reverseSeen = reversing;
            laneSlipped = false;
            if (!reversing && s.countKnown && s.heldCount < in.countCap) {
                s.queue.addAtMouth(BallType.UNKNOWN, t, BallQueue.Source.S1);
                s.heldCount = Math.min(BallQueue.CAPACITY, s.heldCount + 1);
                ballIn = true;
            }
            purgeDirty = true;
            passBalls = 1;
        } else if (pass.open() && !reversing && !reverseSeen && s.countKnown && !laneSlipped && !in.feeding && !in.spinUp) {
            addBalls(pass.count(in.rollerTicks, in.intakeTicks, in.vote), in, s, t); // now, so the intake stops at 4 before a fifth
        }
        laneSlipped |= in.feeding || in.spinUp; // it turns under balls that the gate holds: its travel tells no length
        if (in.s1PassEnd) {
            BallType v = in.vote;
            int balls = pass.onEnd(in.rollerTicks, in.intakeTicks, v);
            if (laneSlipped) {
                balls = passBalls;
            }
            if (reversing || reverseSeen) {
                // a ball left backward through the mouth
                if (s.countKnown && s.heldCount > 0) {
                    s.queue.removeAtMouth();
                    s.heldCount--;
                }
            } else if (s.countKnown && s.queue.size() > 0) {
                if (v != BallType.UNKNOWN) { // a second look past a hole keeps the first one's type
                    s.queue.setType(s.queue.size() - 1, v);
                }
                addBalls(balls, in, s, t);
                if (v == BallType.OPPONENT_NECTAR) {
                    reject(s, t);
                }
            }
            reverseSeen = false;
            packUntilS = t + packS;
        }
        if (in.s1Present) {
            pass.seen(in.rollerTicks, in.intakeTicks);
        }
        // touching balls pass S1 as one, and the last of a full lane stops on it: the pass never ends, but the lane's length tells
        if (!in.s1Present || !in.s2Blocked || reversing || in.feeding) {
            packedSinceS = t;
        } else if (s.countKnown && t - packedSinceS >= PACKED_S) {
            int lane = in.vote.isNectar() ? PACKED_NECTAR : PACKED_POLLEN;
            while (s.heldCount < Math.min(lane, in.countCap)) {
                s.queue.addAtMouth(in.vote, t, BallQueue.Source.S1);
                s.heldCount++;
                ballIn = true;
            }
            laneSlipped = true; // counted: the end of the pass adds none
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
        }
        wasFeeding = in.feeding;
        boolean fell = in.s2Falling && in.feeding;
        boolean sameBall = t - fellS < sameBallS; // false when NaN
        if (fell) {
            fellS = t;
        }
        if (fell && !sameBall) {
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
            if (s.countKnown && s.heldCount == 0 && !sameBall) {
                s.queue.addAtMouth(BallType.UNKNOWN, t, BallQueue.Source.S1);
                s.heldCount = 1;
            }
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
        // after a failed staging it runs by itself: a robot that holds an unknown count does not collect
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

        int limit = s.limitCount();
        boolean full = limit >= in.countCap;
        if (in.collect) {
            collectS = t;
        }
        if (rowHoldS > 0.0 && ballIn && s.countKnown && limit == in.countCap - 1 && in.countCap > 1) {
            holdUntilS = t + rowHoldS;
        }
        boolean clearing = t - collectS < throatClearS || t < holdUntilS + throatClearS; // false when NaN
        if (full && !wasFull && s.countKnown && ballIn) {
            spitUntilS = t + spitS;
        }
        wasFull = full;
        double inward = Math.min(intakePower, limit >= in.countCap - 1 ? lastBallPower
                : limit > 0 ? nextBallPower : intakePower);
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
            next = SuperState.Index.COLLECTING; // the lane alone: no new ball comes in while the count is unknown
            indexerOut = t - purgeStartS < purgeBackS ? indexerReversePower : indexerForwardPower;
        } else if (pass.open()) {
            next = SuperState.Index.TYPING;
            // Also when not collecting: a ball on S1 is not on the lane yet, and only the intake moves it there.
            intakeOut = !full ? inward : 0.0;
            indexerOut = indexerForwardPower * typeSpeedFrac;
        } else if (s.countKnown && s.heldCount > 0 && !in.s2Blocked && !unseenAtGate && !in.feeding && in.indexerOk) {
            next = SuperState.Index.STAGING;
            if (state != SuperState.Index.STAGING) {
                stateSinceS = t;
            }
            if (t - stateSinceS < stageTimeoutS) {
                indexerOut = indexerForwardPower;
            } else if (!in.s2Fault && !in.s1Present) {
                // The lane ran the whole time and nothing reached S2: the count is wrong. A ball may still be stuck
                // aboard, so it is unknown until a purge shows the lane is empty (0) or S2 sees a ball (the old count).
                s.countKnown = false;
            }
            // the lane brought none up: the next ball may lie in the throat, where only the intake moves it
            intakeOut = !full && (in.collect || t - stateSinceS > throatS) ? inward : 0.0;
        } else if ((in.collect || clearing) && !full) {
            next = SuperState.Index.COLLECTING;
            intakeOut = inward;
            boolean packing = !Double.isNaN(packUntilS) && t < packUntilS;
            // with a ball at the gate it still turns: the intake brings a ball only to the throat, short of S1
            indexerOut = !in.s2Blocked || packing ? indexerForwardPower : indexerForwardPower * typeSpeedFrac;
        } else if (s.heldCount > 0 || !s.countKnown) {
            next = SuperState.Index.HOLDING;
        } else {
            next = SuperState.Index.EMPTY;
        }
        if (in.feeding || in.spinUp && in.s2Blocked && indexerOut >= 0.0) {
            indexerOut = indexerForwardPower;
        }
        if (full && intakeOut == 0.0 && !Double.isNaN(spitUntilS) && t < spitUntilS) {
            intakeOut = intakeReversePower;
        }
        if (!in.intakeOk || t < holdUntilS && intakeOut > 0.0) {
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

    /** The open pass now shows {@code balls}: adds those not counted yet. */
    private void addBalls(int balls, In in, SuperState s, double t) {
        for (; passBalls < balls && s.heldCount < in.countCap; passBalls++) {
            s.queue.addAtMouth(in.vote, t, BallQueue.Source.S1);
            s.heldCount = Math.min(BallQueue.CAPACITY, s.heldCount + 1);
            ballIn = true;
        }
    }

    /** A ball can rest at the gate with a hole on the beam: the lane's drive says it is there. */
    private void watchHole(In in, SuperState s, double t) {
        double dt = t - lastS;
        lastS = t;
        if (in.s2Rising || ballOut) {
            unseenMisses = 0;
        }
        fedOut |= ballOut;
        if (in.feeding) {
            feedS = t;
        } else if (t - feedS >= sameBallS) { // false when NaN; the dip's count comes a loop after the feed
            feedS = Double.NaN;
            if (fedUnseen && !fedOut && !in.s2Fault && s.countKnown && ++unseenMisses >= unseenTries) {
                unseenMisses = 0;
                s.countKnown = false; // the gate turned and nothing left: the purge finds out
            }
        }
        if (in.s2Blocked || in.feeding || ballIn || !s.countKnown || s.heldCount == 0
                || in.reverseRoller || in.gentleReverse || in.reverseIndexer) {
            clearRunS = 0.0;
        } else if (indexerOut > 0.0 && dt > 0.0) { // last loop's power: a slower lane needs longer
            clearRunS += indexerOut * dt;
        }
        unseenAtGate = clearRunS >= holeS - 1e-9;
    }

    private void reject(SuperState s, double t) {
        rejectUntilS = t + rejectS;
        pass.reset();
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
