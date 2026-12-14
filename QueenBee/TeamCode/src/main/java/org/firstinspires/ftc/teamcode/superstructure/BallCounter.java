package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Count;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * The ball count and type queue (G407), from concept-H.md section 5 and proposal/sensors.md "Code logic".
 * <ul>
 *   <li>{@code held}: balls in the robot, counted in by S1 entries and out by S2 shot edges.</li>
 *   <li>{@code unconfirmed}: balls that left P1 with no flywheel confirmation (maybe stuck in the bore).</li>
 *   <li>FLOWER tokens: each FLOWER RELIEF pre-counts the pulled POLLEN; the next S1 entry turns it into a held ball.
 *       A token no S1 entry used within {@link Count#TOKEN_TIMEOUT_SEC} stays counted (high, safe) and sets suspect.</li>
 *   <li>Return tokens: own balls pushed back over S1 by a reverse; their next forward pass must not count again.</li>
 *   <li>{@code limitCount = held + unconfirmed + FLOWER tokens}. Every G407 decision uses it, so doubt keeps it high.</li>
 * </ul>
 * The one rule that matters most: {@code held} goes down only on an S2 shot edge or a passed purge check.
 * Pure Java, no FTC imports.
 */
@PortedFrom("skeleton:logic/indexer/BallCounter.java")
public final class BallCounter {
    /** What an S1 entry did. */
    public enum Entry {
        /** A new own ball: held + 1, typed into the queue. */
        COUNTED,
        /** A FLOWER token became a held ball (limitCount unchanged). */
        TOKEN_USED,
        /** A return token was used up (the ball was already counted). */
        RETURN_USED,
        /** Opponent NECTAR or an unclear hue: not counted, reject it now (G408). */
        REJECT,
        /** S1 edge while nothing feeds forward, or during a reverse: no count change. */
        IGNORED
    }

    /**
     * What moved the ball over S1 this loop. S1 sits on the L1 section past the roller, so a ball reaches it when the indexer runs
     * forward, or when the intake roller pushes it in while the indexer is stopped (for example in a shot window or a jam alert).
     */
    public enum Feed {
        /** The indexer runs forward, or the intake roller runs forward at feeding power: a new ball. */
        FORWARD,
        /** Nothing feeds: a ball nudged over S1 by the robot's motion. No count change, no token. */
        STOPPED,
        /** The intake or the indexer runs in reverse: an own ball pushed back. No count change; a return token. */
        REVERSE
    }

    /**
     * The feed from last loop's commanded powers. Any reverse wins (a ball over S1 is then an own ball going back). Else the
     * indexer forward, or the roller at {@link Count#FEED_MIN_ROLLER_POWER} or more, is a forward feed. The roller's hold power for
     * NNNN and NNNP is below that, so a held 4th ball never counts twice.
     */
    public static Feed feedFrom(double indexerPower, double rollerPower) {
        if (indexerPower < 0.0 || rollerPower < 0.0) {
            return Feed.REVERSE;
        }
        if (indexerPower > 0.0 || rollerPower >= Count.FEED_MIN_ROLLER_POWER) {
            return Feed.FORWARD;
        }
        return Feed.STOPPED;
    }

    /** The count carried from AUTO STOP to TeleOp INIT (same app process). */
    public static final class Snapshot {
        public final int held;
        public final int unconfirmed;
        public final List<BallType> types;
        public final boolean suspect;

        Snapshot(int held, int unconfirmed, List<BallType> types, boolean suspect) {
            this.held = held;
            this.unconfirmed = unconfirmed;
            this.types = types;
            this.suspect = suspect;
        }
    }

    private int held;
    private int unconfirmed;
    private final ArrayDeque<BallType> fifo = new ArrayDeque<>();
    private boolean suspect;
    private boolean fullByRest;
    /** Creation times (s) of FLOWER tokens not yet used. Expired ones stay counted. */
    private final List<double[]> flowerTokens = new ArrayList<>();
    /** Creation times (s) of return tokens. */
    private final List<Double> returnTokens = new ArrayList<>();
    private boolean tokenExpiredFlag;
    /** Times (s) of left-pocket entries S3 saw that S1 has not counted yet (GARDEN early count). */
    private final List<Double> earlyPocket = new ArrayList<>();

    /** Seeds the pre-loads at INIT (G304: up to 4). Types in queue order, head first. */
    public void seed(BallType... types) {
        reset();
        for (BallType t : types) {
            fifo.addLast(t);
        }
        held = Math.min(types.length, Count.HELD_CLAMP);
    }

    /** Clears everything (new OpMode). */
    public void reset() {
        held = 0;
        unconfirmed = 0;
        fifo.clear();
        suspect = false;
        fullByRest = false;
        flowerTokens.clear();
        returnTokens.clear();
        tokenExpiredFlag = false;
        earlyPocket.clear();
    }

    /**
     * Any start without the AUTO-to-TeleOp handoff (sensors.md F36): {@code held = 4}, types UNKNOWN, suspect. The intake stays
     * stopped (limitCount is 4) until shots or a passed purge check bring the count down, or the driver re-seeds it in INIT.
     */
    public void seedUnknownFull() {
        reset();
        for (int i = 0; i < Count.MAX_BALLS; i++) {
            fifo.addLast(BallType.UNKNOWN);
        }
        held = Count.MAX_BALLS;
        suspect = true;
    }

    /** The driver counted the balls by eye in INIT: {@code n} balls (0 to 4), types UNKNOWN, suspect stays set. */
    public void seedByDriver(int n) {
        reset();
        n = Math.max(0, Math.min(Count.MAX_BALLS, n));
        for (int i = 0; i < n; i++) {
            fifo.addLast(BallType.UNKNOWN);
        }
        held = n;
        suspect = true;
    }

    /**
     * The count to carry into TeleOp. A FLOWER token not yet used is a pulled ball on its way in, so it is carried as a held
     * ball of type UNKNOWN (high, safe). Return tokens are dropped (their balls are already counted).
     */
    public Snapshot snapshot() {
        List<BallType> types = new ArrayList<>(fifo);
        int h = held;
        for (int i = 0; i < flowerTokens.size(); i++) {
            types.add(BallType.UNKNOWN);
            h++;
        }
        boolean s = suspect || !flowerTokens.isEmpty();
        return new Snapshot(Math.min(h, Count.HELD_CLAMP), unconfirmed, types, s);
    }

    /** Restores a carried count (TeleOp INIT after AUTO). */
    public void restore(Snapshot s) {
        reset();
        for (BallType t : s.types) {
            fifo.addLast(t);
        }
        held = Math.min(s.held, Count.HELD_CLAMP);
        unconfirmed = s.unconfirmed;
        suspect = s.suspect;
        while (fifo.size() < held) {
            fifo.addLast(BallType.UNKNOWN);
        }
        while (fifo.size() > held) {
            fifo.pollLast();
        }
    }

    /** An S1 rising edge with the indexer forward ({@code true}) or in reverse ({@code false}). See {@link #onS1Entry(BallType, Feed, boolean, double)}. */
    public Entry onS1Entry(BallType type, boolean indexerForward, boolean webcamConfirmed, double nowSec) {
        return onS1Entry(type, indexerForward ? Feed.FORWARD : Feed.REVERSE, webcamConfirmed, nowSec);
    }

    /**
     * An S1 rising edge.
     *
     * @param type            the 1-sample type
     * @param feed            what moved the ball (see {@link #feedFrom})
     * @param webcamConfirmed true when the webcam tracked this exact ball into the mouth as an own ball (lets an unclear hue count)
     */
    public Entry onS1Entry(BallType type, Feed feed, boolean webcamConfirmed, double nowSec) {
        if (feed == Feed.REVERSE) {
            // Rule 6: a ball seen on S1 during a reverse is an own ball pushed back: add a return token so its next forward pass
            // does not count again. No count change.
            returnTokens.add(nowSec);
            return Entry.IGNORED;
        }
        if (feed == Feed.STOPPED) {
            // Nothing feeds: no count change and no token.
            return Entry.IGNORED;
        }
        // FORWARD. The intake roller pushing a ball over S1 while the indexer is stopped (shot window, jam alert) counts too: that
        // ball is new, and a count that is too low is the dangerous direction (G407).
        if (type == BallType.OPPONENT_NECTAR) {
            return Entry.REJECT;
        }
        if (type == BallType.UNKNOWN && Count.REJECT_UNCLEAR && !webcamConfirmed) {
            return Entry.REJECT;
        }
        if (!earlyPocket.isEmpty()) {
            earlyPocket.remove(0);
        }
        if (!returnTokens.isEmpty()) {
            returnTokens.remove(0);
            return Entry.RETURN_USED;
        }
        fifo.addLast(type == BallType.OPPONENT_NECTAR ? BallType.UNKNOWN : type);
        held = Math.min(held + 1, Count.HELD_CLAMP);
        if (!flowerTokens.isEmpty()) {
            flowerTokens.remove(0);
            return Entry.TOKEN_USED;
        }
        return Entry.COUNTED;
    }

    /** An S1 falling edge during any intake or indexer reverse: a ball may have left out the front. The count stays (high). */
    public void onS1FallDuringReverse() {
        suspect = true;
    }

    /** A pass longer than 1.5 single-ball lengths: two touching balls. Add one more, type unknown. */
    public void onDoublePass() {
        fifo.addLast(BallType.UNKNOWN);
        held = Math.min(held + 1, Count.HELD_CLAMP);
        suspect = true;
    }

    /**
     * S1 stays on with the indexer forward for {@link Count#S1_REST_SEC}: a ball rests at S1, so the queue is full.
     * {@code held = max(held, 4)}; suspect if that raised it.
     */
    public void onS1Resting() {
        fullByRest = true;
        if (held < Count.MAX_BALLS) {
            while (fifo.size() < Count.MAX_BALLS) {
                fifo.addLast(BallType.UNKNOWN);
            }
            held = Count.MAX_BALLS;
            suspect = true;
        }
    }

    /** Intake over-current with the visor open and held of 3 or more (or with S1 dead): treat the lane as full. */
    public void forceFull() {
        onS1Resting();
    }

    /** FLOWER RELIEF: the pulled POLLEN is on its way to S1. Counts at once. */
    public void addFlowerToken(double nowSec) {
        flowerTokens.add(new double[]{nowSec, 0});
    }

    /**
     * S3 saw a ball enter the left pocket (GARDEN early count, concept-H.md 5). It counts in {@link #predictedCount()} and
     * {@link #full()} until S1 counts a ball or {@link Count#POCKET_EARLY_SEC} passes (then S1 alone counts it, as normal).
     */
    public void onPocketEntry(double nowSec) {
        earlyPocket.add(nowSec);
    }

    /** Ages the tokens. Call every loop. */
    public void update(double nowSec) {
        for (double[] t : flowerTokens) {
            if (t[1] == 0 && nowSec - t[0] > Count.TOKEN_TIMEOUT_SEC) {
                t[1] = 1;  // expired: stays counted
                tokenExpiredFlag = true;
                suspect = true;
            }
        }
        Iterator<Double> it = returnTokens.iterator();
        while (it.hasNext()) {
            if (nowSec - it.next() > Count.TOKEN_TIMEOUT_SEC) {
                it.remove();
                suspect = true;
            }
        }
        Iterator<Double> pk = earlyPocket.iterator();
        while (pk.hasNext()) {
            if (nowSec - pk.next() > Count.POCKET_EARLY_SEC) {
                pk.remove();
            }
        }
    }

    /** True once if a FLOWER token expired since the last call (the FLOWER tool then stows). */
    public boolean takeTokenExpired() {
        boolean f = tokenExpiredFlag;
        tokenExpiredFlag = false;
        return f;
    }

    /** True if a FLOWER token is waiting and has not expired. */
    public boolean flowerTokenPending() {
        for (double[] t : flowerTokens) {
            if (t[1] == 0) {
                return true;
            }
        }
        return false;
    }

    /** Result of one gate window. */
    public static final class ShotResult {
        public final int popped;
        public final int confirmed;
        public final boolean suspectRaised;
        public final List<BallType> types;

        ShotResult(int popped, int confirmed, boolean suspectRaised, List<BallType> types) {
            this.popped = popped;
            this.confirmed = confirmed;
            this.suspectRaised = suspectRaised;
            this.types = types;
        }
    }

    /**
     * Applies one gate window (sensors.md "Shot"): {@code e} S2 full-to-empty edges and {@code c} flywheel confirmation events.
     * {@code held -= e} (never more), pop e types, {@code confirmed = min(c, e + u)}, {@code u = e + u - confirmed},
     * suspect if {@code c > e + u}.
     */
    public ShotResult applyShotWindow(int e, int c) {
        e = Math.max(0, e);
        c = Math.max(0, c);
        int u = unconfirmed;
        int pop = Math.min(e, held);
        List<BallType> types = new ArrayList<>();
        for (int i = 0; i < pop; i++) {
            BallType t = fifo.pollFirst();
            types.add(t == null ? BallType.UNKNOWN : t);
        }
        held -= pop;
        if (held < Count.MAX_BALLS) {
            fullByRest = false;
        }
        int confirmed = Math.min(c, e + u);
        unconfirmed = e + u - confirmed;
        boolean raised = c > e + u;
        if (raised) {
            suspect = true;
        }
        return new ShotResult(pop, confirmed, raised, types);
    }

    /** Re-anchor rule 1 (upward only): P1 staged and settled while held is 0. Held becomes 1, type unknown. */
    public void onStagedWithEmptyCount() {
        if (held == 0) {
            held = 1;
            fifo.clear();
            fifo.addLast(BallType.UNKNOWN);
            suspect = true;
        }
    }

    /** A passed purge check: the only downward reset. Keeps {@code unconfirmed} and the FLOWER tokens. */
    public void purgePassed() {
        held = 0;
        fifo.clear();
        fullByRest = false;
        suspect = true;
        earlyPocket.clear();
    }

    /** The driver cleared the suspect flag (Robot Check or a clean volley). */
    public void clearSuspect() {
        suspect = false;
    }

    public int held() {
        return held;
    }

    public int unconfirmed() {
        return unconfirmed;
    }

    public int flowerTokens() {
        return flowerTokens.size();
    }

    /** {@code held + unconfirmed + FLOWER tokens}: every G407 decision uses this. */
    public int limitCount() {
        return held + unconfirmed + flowerTokens.size();
    }

    /** limitCount plus the left-pocket entries S3 saw early (GARDEN). */
    public int predictedCount() {
        return limitCount() + earlyPocket.size();
    }

    /** True at a predicted 4 or more (or a ball resting at S1): stop intaking. */
    public boolean full() {
        return predictedCount() >= Count.MAX_BALLS || fullByRest;
    }

    /** FLOWER pulls still allowed: {@code 4 - limitCount}, at least 0. */
    public int pullsAllowed() {
        return full() ? 0 : Math.max(0, Count.MAX_BALLS - limitCount());
    }

    /** GARDEN may start only when held + unconfirmed (+ tokens) + GARDEN balls left is 4 or less. */
    public boolean gardenStartAllowed(int gardenBallsLeft) {
        return predictedCount() + Math.max(0, gardenBallsLeft) <= Count.MAX_BALLS && !fullByRest;
    }

    public boolean suspect() {
        return suspect;
    }

    /** True if a ball rests at S1 (the queue is full by the resting rule). */
    public boolean fullByRest() {
        return fullByRest;
    }

    /** The next ball to fire (null if none). */
    public BallType head() {
        return fifo.peekFirst();
    }

    /** Count of POLLEN and own NECTAR held (for the Kinetic heldCount topics): {pollen, nectar, unknown}. */
    public int[] typeCounts() {
        int p = 0;
        int n = 0;
        int q = 0;
        for (BallType t : fifo) {
            if (t == BallType.POLLEN) {
                p++;
            } else if (t.isNectar()) {
                n++;
            } else {
                q++;
            }
        }
        return new int[]{p, n, q};
    }

    /** The queue as letters, head first, for example "NNP". */
    public String mix() {
        StringBuilder sb = new StringBuilder();
        for (BallType t : fifo) {
            sb.append(t.letter());
        }
        return sb.toString();
    }

    /**
     * FULL without the reverse pulse for NNNN and NNNP: when the first three balls are NECTAR, the 4th sits under the roller and a
     * pulse would eject it (concept-H.md 5, review A7).
     */
    public boolean skipReversePulse() {
        if (fifo.size() < 3) {
            return false;
        }
        Iterator<BallType> it = fifo.iterator();
        for (int i = 0; i < 3; i++) {
            if (!it.next().isNectar()) {
                return false;
            }
        }
        return true;
    }
}
