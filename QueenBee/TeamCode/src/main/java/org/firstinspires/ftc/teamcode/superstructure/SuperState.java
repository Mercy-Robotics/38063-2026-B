package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

/**
 * The superstructure's state after step 9 ({@code RobotState.sup}), read by TeleOp, the shot step, localization,
 * telemetry, and the log. SI units. Every enum is logged as its ordinal, so its order is the log order: append only.
 */
public final class SuperState {
    public enum Index { EMPTY, COLLECTING, TYPING, STAGING, HOLDING, REJECT, JAM_CLEAR }

    public enum Gate {
        /** After a restart: the first feed gets the longer timeout, and its S2 edge sets the phase. */
        UNKNOWN_PHASE,
        /** The finger shut. */
        CLOSED,
        /** One turn (a feed). */
        TURNING,
        /** Recovery 1: the rest of the turn at the slow rate. */
        SLOW_FINISH,
        /** Recovery 2: the indexer briefly reversed. */
        REVERSE,
        /** Recovery 2: the one retry feed. */
        RETRY,
        /** No more feeding in this OpMode. */
        FAULT
    }

    public enum Fire { IDLE, FEED_ONE, RECOVER, DONE, ABORT }

    public enum Aim { STOWED, TRACKING, READY, BLOCKED }

    public enum Lift { ZERO_UNKNOWN, DOWN, MOVING, UP, REZERO }

    public enum Shovel { STOW, TO_GATE, GATE, SWEEP_OUT, DOCK, SEAT, DRAIN, HOLD, BACK_OFF, SWEEP_IN, FAULT, TUNE }

    public enum Zero {
        /** INIT, before the confirm on the +200 deg stop. */
        UNCONFIRMED,
        VALID,
        /** Lost: no turret shots until a re-home. */
        INVALID,
        /** Invalid for the rest of the OpMode. */
        FAULT
    }

    public enum Rehome { IDLE, WAIT_SAFE, SEEK, DETECT, SET, BACK_OFF, VERIFY, FAULT }

    public enum JamMotor { INTAKE, INDEXER, LIFT, FLYWHEEL }

    public enum JamState { NORMAL, SUSPECT_ENC, SUSPECT_CUR, JAM, REVERSE, OVERLOAD, FAULT }

    public enum Pocket { UNKNOWN, EMPTY, HELD }

    public enum Mech { LIFT, TURRET, HOOD, SHOVEL }

    public static final class Jam {
        public JamState state = JamState.NORMAL;
        /** Reverse-and-retry tries in this episode (fault after 3). */
        public int tries;
        /** SUSPECT episodes the other source did not confirm. */
        public int disagreements;
        /** The over-current bit stayed set at command 0: it is ignored until the next INIT. */
        public boolean overcurrentStuck;
        /** The encoder read no motion during a reverse burst while the current stayed clear. */
        public boolean encoderSuspect;
        public boolean sensorDisagree;
        public double stateS;

        public void clear() {
            state = JamState.NORMAL;
            tries = 0;
            disagreements = 0;
            overcurrentStuck = false;
            encoderSuspect = false;
            sensorDisagree = false;
            stateS = 0.0;
        }

        void write(LogRecord r) {
            r.putEnum(state);
            r.putInt(tries);
            r.putInt(disagreements);
            r.putByte((overcurrentStuck ? 1 : 0) | (encoderSuspect ? 2 : 0) | (sensorDisagree ? 4 : 0));
            r.putDouble(stateS);
        }

        void read(LogRecord r) {
            JamState s = r.getEnum(JAM_STATES);
            state = s == null ? JamState.NORMAL : s;
            tries = r.getInt();
            disagreements = r.getInt();
            int f = r.getByte();
            overcurrentStuck = (f & 1) != 0;
            encoderSuspect = (f & 2) != 0;
            sensorDisagree = (f & 4) != 0;
            stateS = r.getDouble();
        }
    }

    // LED and rumble asks (bits)
    /** Red fast: a loop error, sticks only, a FATAL, or a latched fault. */
    public static final int LED_FAULT = 1;
    /** Red and orange. */
    public static final int LED_EH_LOST = 1 << 1;
    /** Orange slow. */
    public static final int LED_ZERO_INVALID = 1 << 2;
    /** Green fast. */
    public static final int LED_FIRING = 1 << 3;
    /** Green solid. */
    public static final int LED_SHOT_READY = 1 << 4;
    /** Yellow slow: score asked but refused. */
    public static final int LED_SCORE_REFUSED = 1 << 5;
    /** Violet. */
    public static final int LED_FLOWER = 1 << 6;
    /** Sage. */
    public static final int LED_COLLECTING = 1 << 7;
    /** The open gate waits for the flywheel to stop before it closes or loads. */
    public static final int LED_GATE_WAIT = 1 << 8;
    /** The gate stays faulted after the automatic retries. */
    public static final int LED_GATE_RETRIES_SPENT = 1 << 9;

    /** Holding the intake while full (G407). */
    public static final int RUMBLE_FULL = 1;
    /** Raised for one loop. */
    public static final int RUMBLE_FAULT = 1 << 1;
    /** The first loop of a refusal. */
    public static final int RUMBLE_REFUSED = 1 << 2;
    public static final int RUMBLE_FIRED = 1 << 3;
    /** INIT, no rumble of its own: an RS confirm now keeps AUTO's turret zero (turret off the stop). */
    public static final int RUMBLE_TURRET_KEPT = 1 << 4;

    private static final Index[] INDEX = Index.values();
    private static final Gate[] GATE = Gate.values();
    private static final Fire[] FIRE = Fire.values();
    private static final Aim[] AIM = Aim.values();
    private static final Lift[] LIFT = Lift.values();
    private static final Shovel[] SHOVEL = Shovel.values();
    private static final Zero[] ZERO = Zero.values();
    private static final Rehome[] REHOME = Rehome.values();
    private static final JamState[] JAM_STATES = JamState.values();
    private static final Pocket[] POCKETS = Pocket.values();
    private static final BallType[] BALL_TYPES = BallType.values();
    public static final int JAM_COUNT = 4;
    public static final int MECH_COUNT = 4;
    public static final int GOAL_COUNT = Goal.values().length;

    /** The goal that ran, after the rule guards and the degraded modes. */
    public Goal goal = Goal.IDLE;
    public TeleOpMode mode = TeleOpMode.AUTO_SCORE;

    public Index index = Index.EMPTY;
    public Gate gate = Gate.UNKNOWN_PHASE;
    public Fire fire = Fire.IDLE;
    public Aim aim = Aim.STOWED;
    public Lift lift = Lift.ZERO_UNKNOWN;
    public Shovel shovel = Shovel.STOW;
    /** From the feedback, or the last commanded pose. */
    public ShovelPose shovelPose = ShovelPose.STOW;
    public Zero zero = Zero.UNCONFIRMED;
    public Rehome rehome = Rehome.IDLE;
    /** Failed tries this OpMode. */
    public int rehomeTries;
    public final Jam[] jam = new Jam[JAM_COUNT];

    /** Meaningful only when {@link #countKnown}. */
    public int heldCount;
    /** False until a driver entry or the purge check; an unknown count acts as 4 (G407). */
    public boolean countKnown;
    /** Physical order, head first. */
    public final BallQueue queue = new BallQueue();
    /** Balls fired this OpMode. */
    public int launchCount;
    public Pocket pocketLeft = Pocket.UNKNOWN;
    public Pocket pocketRight = Pocket.UNKNOWN;

    public boolean gateFault;
    public boolean s2Fault;
    public boolean ehLost;
    /** The gate is open after a retry and a held shot keeps the lane from loading. */
    public boolean gateLetGo;
    /** Range faults per {@link Mech}. */
    public final boolean[] rangeLatch = new boolean[MECH_COUNT];
    /** The newest refusal per {@link Goal}; NONE when the goal last ran. */
    public final Refusal[] refusal = new Refusal[GOAL_COUNT];

    public int ledFlags;
    public int rumbleFlags;

    /** The feed window is open. The shot step reads these fire events on the next loop. */
    public boolean feedWindowOpen;
    public boolean ballFired;
    public BallType firedPiece = BallType.UNKNOWN;
    /** Loop time (s). */
    public double firedTimeS;

    public boolean ballStaged;
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;

    public boolean turretZeroValid;
    /** A hand zero no tag has agreed with. */
    public boolean turretUntagged;
    /** The hand or carried zero was found wrong in this OpMode. Not logged. */
    public boolean turretZeroWrong;
    /** Turret angle at raw count 0 (rad). */
    public double turretZeroRad;
    public boolean liftZeroValid;
    /** Encoder counts at the lower stop. */
    public long liftZeroCounts;

    public SuperState() {
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i] = new Jam();
        }
        clear();
    }

    public void clear() {
        goal = Goal.IDLE;
        mode = TeleOpMode.AUTO_SCORE;
        index = Index.EMPTY;
        gate = Gate.UNKNOWN_PHASE;
        fire = Fire.IDLE;
        aim = Aim.STOWED;
        lift = Lift.ZERO_UNKNOWN;
        shovel = Shovel.STOW;
        shovelPose = ShovelPose.STOW;
        zero = Zero.UNCONFIRMED;
        rehome = Rehome.IDLE;
        rehomeTries = 0;
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i].clear();
        }
        heldCount = 0;
        countKnown = false;
        queue.clear();
        launchCount = 0;
        pocketLeft = Pocket.UNKNOWN;
        pocketRight = Pocket.UNKNOWN;
        gateFault = false;
        s2Fault = false;
        ehLost = false;
        gateLetGo = false;
        for (int i = 0; i < MECH_COUNT; i++) {
            rangeLatch[i] = false;
        }
        for (int i = 0; i < GOAL_COUNT; i++) {
            refusal[i] = Refusal.NONE;
        }
        ledFlags = 0;
        rumbleFlags = 0;
        clearEvents();
        ballStaged = false;
        gateKnown = false;
        gatePhaseRad = 0.0;
        gateRateRadPerS = 0.0;
        hoodFeedbackValid = false;
        hoodRad = 0.0;
        hoodRateRadPerS = 0.0;
        liftKnown = false;
        liftM = 0.0;
        liftSpeedMps = 0.0;
        turretZeroValid = false;
        turretUntagged = false;
        turretZeroWrong = false;
        turretZeroRad = 0.0;
        liftZeroValid = false;
        liftZeroCounts = 0L;
    }

    /** One-loop events and asks off. */
    public void clearEvents() {
        ballFired = false;
        firedPiece = BallType.UNKNOWN;
        firedTimeS = 0.0;
        feedWindowOpen = false;
        ledFlags = 0;
        rumbleFlags = 0;
    }

    public Jam jam(JamMotor m) {
        return jam[m.ordinal()];
    }

    public boolean rangeLatched(Mech m) {
        return rangeLatch[m.ordinal()];
    }

    public Refusal refusal(Goal g) {
        return g == null ? Refusal.NONE : refusal[g.ordinal()];
    }

    public void refuse(Goal g, Refusal r) {
        if (g != null) {
            refusal[g.ordinal()] = r == null ? Refusal.NONE : r;
        }
    }

    /** The count for G407: unknown acts as 4, and it never reads below the queue. */
    public int limitCount() {
        return countKnown ? Math.max(heldCount, queue.size()) : BallQueue.CAPACITY;
    }

    public void write(LogRecord r) {
        r.putEnum(goal);
        r.putEnum(mode);
        r.putEnum(index);
        r.putEnum(gate);
        r.putEnum(fire);
        r.putEnum(aim);
        r.putEnum(lift);
        r.putEnum(shovel);
        r.putEnum(shovelPose);
        r.putEnum(zero);
        r.putEnum(rehome);
        r.putInt(rehomeTries);
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i].write(r);
        }
        r.putInt(heldCount);
        r.putBool(countKnown);
        queue.write(r);
        r.putInt(launchCount);
        r.putEnum(pocketLeft);
        r.putEnum(pocketRight);
        r.putByte((gateFault ? 1 : 0) | (s2Fault ? 2 : 0) | (ehLost ? 4 : 0) | (gateLetGo ? 128 : 0)); // 8 to 64 are the match code's
        r.putBools(rangeLatch, MECH_COUNT);
        for (int i = 0; i < GOAL_COUNT; i++) {
            r.putByte(refusal[i] == null ? 0 : refusal[i].code);
        }
        r.putInt(ledFlags);
        r.putInt(rumbleFlags);
        r.putBool(feedWindowOpen);
        r.putBool(ballFired);
        r.putEnum(firedPiece);
        r.putDouble(firedTimeS);
        r.putBool(ballStaged);
        r.putBool(gateKnown);
        r.putDouble(gatePhaseRad);
        r.putDouble(gateRateRadPerS);
        r.putBool(hoodFeedbackValid);
        r.putDouble(hoodRad);
        r.putDouble(hoodRateRadPerS);
        r.putBool(liftKnown);
        r.putDouble(liftM);
        r.putDouble(liftSpeedMps);
        r.putBool(turretZeroValid);
        r.putDouble(turretZeroRad);
        r.putBool(liftZeroValid);
        r.putLong(liftZeroCounts);
    }

    /** Reads what {@link #write} wrote; a bad enum code reads as the start state. */
    public void read(LogRecord r) {
        goal = Goal.of(r.getByte());
        mode = TeleOpMode.of(r.getByte());
        index = or(r.getEnum(INDEX), Index.EMPTY);
        gate = or(r.getEnum(GATE), Gate.UNKNOWN_PHASE);
        fire = or(r.getEnum(FIRE), Fire.IDLE);
        aim = or(r.getEnum(AIM), Aim.STOWED);
        lift = or(r.getEnum(LIFT), Lift.ZERO_UNKNOWN);
        shovel = or(r.getEnum(SHOVEL), Shovel.STOW);
        shovelPose = ShovelPose.of(r.getByte());
        zero = or(r.getEnum(ZERO), Zero.UNCONFIRMED);
        rehome = or(r.getEnum(REHOME), Rehome.IDLE);
        rehomeTries = r.getInt();
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i].read(r);
        }
        heldCount = r.getInt();
        countKnown = r.getBool();
        queue.read(r);
        launchCount = r.getInt();
        pocketLeft = or(r.getEnum(POCKETS), Pocket.UNKNOWN);
        pocketRight = or(r.getEnum(POCKETS), Pocket.UNKNOWN);
        int f = r.getByte();
        gateFault = (f & 1) != 0;
        s2Fault = (f & 2) != 0;
        ehLost = (f & 4) != 0;
        gateLetGo = (f & 128) != 0;
        r.getBools(rangeLatch, MECH_COUNT);
        for (int i = 0; i < GOAL_COUNT; i++) {
            refusal[i] = Refusal.of(r.getByte());
        }
        ledFlags = r.getInt();
        rumbleFlags = r.getInt();
        feedWindowOpen = r.getBool();
        ballFired = r.getBool();
        firedPiece = or(r.getEnum(BALL_TYPES), BallType.UNKNOWN);
        firedTimeS = r.getDouble();
        ballStaged = r.getBool();
        gateKnown = r.getBool();
        gatePhaseRad = r.getDouble();
        gateRateRadPerS = r.getDouble();
        hoodFeedbackValid = r.getBool();
        hoodRad = r.getDouble();
        hoodRateRadPerS = r.getDouble();
        liftKnown = r.getBool();
        liftM = r.getDouble();
        liftSpeedMps = r.getDouble();
        turretZeroValid = r.getBool();
        turretZeroRad = r.getDouble();
        liftZeroValid = r.getBool();
        liftZeroCounts = r.getLong();
    }

    private static <E> E or(E v, E fallback) {
        return v == null ? fallback : v;
    }
}
