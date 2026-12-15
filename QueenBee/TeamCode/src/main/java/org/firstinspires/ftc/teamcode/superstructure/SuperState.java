package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

/**
 * The superstructure's state after step 9 (ARCHITECTURE.md 10; M5-PLAN.md 3.1), held in {@code RobotState.sup}: the
 * state of each sub-machine, one {@link Jam} record per Expansion Hub motor, the ball count and {@link BallQueue}, the
 * corner pockets, the fault flags, the newest {@link Refusal} per goal, the LED and rumble asks the machines raise, the
 * fire events the shot step applies one loop later (G8), the mechanism readings the shot step needs, and the turret and
 * lift zeros for localization. SUPER writes it; TELEOP, the shot step, localization, telemetry, and the log read it.
 * <p>
 * Pure, SI (meters, radians, seconds), preallocated. {@link #write} and {@link #read} give a fixed-size record; every
 * enum is written as its ordinal, so each enum's code order is its log order: append only. The shovel is FLOWER only
 * (never a floor scoop).
 */
public final class SuperState {
    /** {@code IndexMachine} (ARCHITECTURE.md 10.2); the HOLDING count is {@link #heldCount}. */
    public enum Index { EMPTY, COLLECTING, TYPING, STAGING, HOLDING, REJECT, JAM_CLEAR }

    /** {@code GateCrank} (ARCHITECTURE.md 10.3): the open-loop crank and its recovery steps. */
    public enum Gate {
        /** After a restart: the first feed runs with the longer timeout, and its S2 edge sets the phase. */
        UNKNOWN_PHASE,
        /** At its closed phase (the finger shut). */
        CLOSED,
        /** One turn running (a feed). */
        TURNING,
        /** Recovery 1: the remaining estimated turn at the slow rate. */
        SLOW_FINISH,
        /** Recovery 2: the indexer briefly reversed. */
        REVERSE,
        /** Recovery 2: the one retry feed. */
        RETRY,
        /** GATE_FAULT: no feeding until re-phased. */
        FAULT
    }

    /** {@code FireMachine} (ARCHITECTURE.md 10.2). */
    public enum Fire { IDLE, FEED_ONE, RECOVER, DONE, ABORT }

    /** {@code AimMachine} (ARCHITECTURE.md 10.2). */
    public enum Aim { STOWED, TRACKING, READY, BLOCKED }

    /** {@code LiftMachine} (ARCHITECTURE.md 10.2, 7.3). */
    public enum Lift { ZERO_UNKNOWN, DOWN, MOVING, UP, REZERO }

    /** {@code ShovelMachine} v2 (M5-PLAN.md 5.1): STOW, GATE, DEPLOY's sub-states, FAULT, TUNE [VERIFY SHOVEL-v2]. */
    public enum Shovel { STOW, TO_GATE, GATE, SWEEP_OUT, DOCK, SEAT, DRAIN, HOLD, BACK_OFF, SWEEP_IN, FAULT, TUNE }

    /** {@code TurretZero} (ARCHITECTURE.md 7.3). */
    public enum Zero {
        /** INIT before the confirm on the -200 deg stop (no valid hand-off). */
        UNCONFIRMED,
        VALID,
        /** Lost (a jump while moving, the static lost): no turret shots until a re-home. */
        INVALID,
        /** REHOME_FAULT: invalid for the rest of the OpMode. */
        FAULT
    }

    /** {@code TurretRehome} (ARCHITECTURE.md 7.3, decision A5). */
    public enum Rehome { IDLE, WAIT_SAFE, SEEK, DETECT, SET, BACK_OFF, VERIFY, FAULT }

    /** The Expansion Hub motors each with a {@code JamWatch} (decision J1). */
    public enum JamMotor { INTAKE, INDEXER, LIFT, FLYWHEEL }

    /** One {@code JamWatch} result (ARCHITECTURE.md 7.2 J1 table). */
    public enum JamState { NORMAL, SUSPECT_ENC, SUSPECT_CUR, JAM, REVERSE, OVERLOAD, FAULT }

    /** A corner pocket (G18): unknown refuses SEAT and DRAIN. */
    public enum Pocket { UNKNOWN, EMPTY, HELD }

    /** Mechanisms with a {@code FAULT_RANGE} latch (ARCHITECTURE.md 7.2). */
    public enum Mech { LIFT, TURRET, HOOD, SHOVEL }

    /** One Expansion Hub motor's jam watch (decision J1). */
    public static final class Jam {
        public JamState state = JamState.NORMAL;
        /** Reverse-and-retry tries in this episode (fault after 3). */
        public int tries;
        /** SUSPECT episodes that ended without the other source agreeing (JAM_SENSOR_DISAGREE at 3). */
        public int disagreements;
        /** The over-current bit stayed set at command 0: C is ignored until the next INIT. */
        public boolean overcurrentStuck;
        /** E read no motion during a reverse burst while C stayed clear. */
        public boolean encoderSuspect;
        /** JAM_SENSOR_DISAGREE raised. */
        public boolean sensorDisagree;
        /** Seconds in {@link #state}. */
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

        public void copyFrom(Jam o) {
            state = o.state;
            tries = o.tries;
            disagreements = o.disagreements;
            overcurrentStuck = o.overcurrentStuck;
            encoderSuspect = o.encoderSuspect;
            sensorDisagree = o.sensorDisagree;
            stateS = o.stateS;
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

    // ---- LED and rumble asks (bits; TELEOP's Leds and Feedback turn them into the PORT-MAP.md 6.7 tables)
    /** A loop error, sticks only, a FATAL, or a latched fault: red fast. */
    public static final int LED_FAULT = 1;
    /** The Expansion Hub is lost: red and orange. */
    public static final int LED_EH_LOST = 1 << 1;
    /** The turret zero is INVALID or re-homing: orange slow. */
    public static final int LED_ZERO_INVALID = 1 << 2;
    /** FEED_ONE: green fast. */
    public static final int LED_FIRING = 1 << 3;
    /** The fire gate passes: green solid. */
    public static final int LED_SHOT_READY = 1 << 4;
    /** Score asked but refused: yellow slow. */
    public static final int LED_SCORE_REFUSED = 1 << 5;
    /** A FLOWER pull runs: violet. */
    public static final int LED_FLOWER = 1 << 6;
    /** Collecting: sage. */
    public static final int LED_COLLECTING = 1 << 7;

    /** Holding the intake while full (G407): one long rumble every 1 s. */
    public static final int RUMBLE_FULL = 1;
    /** A fault was raised this loop: 500 ms. */
    public static final int RUMBLE_FAULT = 1 << 1;
    /** A goal was refused this loop (the first loop of the episode). */
    public static final int RUMBLE_REFUSED = 1 << 2;
    /** A ball fired this loop. */
    public static final int RUMBLE_FIRED = 1 << 3;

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
    /** Jam records (one per {@link JamMotor}). */
    public static final int JAM_COUNT = 4;
    /** Range latches (one per {@link Mech}). */
    public static final int MECH_COUNT = 4;
    /** Refusal slots (one per {@link Goal}). */
    public static final int GOAL_COUNT = Goal.values().length;

    // ---- goal and mode
    /** The goal the superstructure ran this loop (after the rule guards and the degraded modes). */
    public Goal goal = Goal.IDLE;
    /** The TeleOp mode it ran under. */
    public TeleOpMode mode = TeleOpMode.AUTO_SCORE;

    // ---- sub-machines
    public Index index = Index.EMPTY;
    public Gate gate = Gate.UNKNOWN_PHASE;
    public Fire fire = Fire.IDLE;
    public Aim aim = Aim.STOWED;
    public Lift lift = Lift.ZERO_UNKNOWN;
    public Shovel shovel = Shovel.STOW;
    /** The shovel's pose on the clearance-map axis (from its feedback, or its last commanded pose). */
    public ShovelPose shovelPose = ShovelPose.STOW;
    public Zero zero = Zero.UNCONFIRMED;
    public Rehome rehome = Rehome.IDLE;
    /** Failed re-home tries this OpMode (REHOME_FAULT at 2). */
    public int rehomeTries;
    public final Jam[] jam = new Jam[JAM_COUNT];

    // ---- balls
    /** Balls held (S2 is the count authority); meaningful only when {@link #countKnown}. */
    public int heldCount;
    /** False until a driver entry, a hand-off, or the purge check: UNKNOWN acts as 4 for G407. */
    public boolean countKnown;
    /** The balls in physical order, head first. */
    public final BallQueue queue = new BallQueue();
    /** Balls fired this OpMode (Kinetic's launchCount role). */
    public int launchCount;
    public Pocket pocketLeft = Pocket.UNKNOWN;
    public Pocket pocketRight = Pocket.UNKNOWN;

    // ---- faults
    public boolean gateFault;
    public boolean s2Fault;
    public boolean ehLost;
    /** {@code FAULT_RANGE} per {@link Mech}; cleared only by a re-home after START or the next INIT confirm. */
    public final boolean[] rangeLatch = new boolean[MECH_COUNT];
    /** The newest refusal per {@link Goal} (by ordinal); {@link Refusal#NONE} when the goal last ran. */
    public final Refusal[] refusal = new Refusal[GOAL_COUNT];

    // ---- feedback asks
    /** {@code LED_*} bits raised this loop. */
    public int ledFlags;
    /** {@code RUMBLE_*} bits raised this loop. */
    public int rumbleFlags;

    // ---- fire events (G8: the shot step applies them on the next loop)
    /** The gate crank's feed window is open (the solver's volley latch). */
    public boolean feedWindowOpen;
    /** A ball left this loop (S2 edge plus the wheel dip). */
    public boolean ballFired;
    /** The fired ball's piece. */
    public BallType firedPiece = BallType.UNKNOWN;
    /** Loop time of the fired ball (s since the OpMode's first loop). */
    public double firedTimeS;

    // ---- the shot step's mechanism sources (M4's "unknown" sources)
    /** A ball sits at the gate (S2). */
    public boolean ballStaged;
    /** The gate crank's phase and rate are known. */
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    /** The hood two-point feedback map is set and the reading is fresh (G10). */
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    /** The lift is zeroed and read. */
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;

    // ---- zeros for localization (LocalizationStep.setMechanismZeros)
    public boolean turretZeroValid;
    /** Turret angle at raw count 0 (rad): the offset zero, never an encoder write. */
    public double turretZeroRad;
    public boolean liftZeroValid;
    /** Lift encoder counts at the lower stop. */
    public long liftZeroCounts;

    public SuperState() {
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i] = new Jam();
        }
        clear();
    }

    /** A new OpMode: every machine at its start state, nothing known. */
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
        turretZeroRad = 0.0;
        liftZeroValid = false;
        liftZeroCounts = 0L;
    }

    /** Step 9 start: the one-loop events and asks off (the machines raise them again if they still hold). */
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

    /** The newest refusal of {@code g}. */
    public Refusal refusal(Goal g) {
        return g == null ? Refusal.NONE : refusal[g.ordinal()];
    }

    /** Records {@code r} as the newest refusal of {@code g} (NONE clears it). */
    public void refuse(Goal g, Refusal r) {
        if (g != null) {
            refusal[g.ordinal()] = r == null ? Refusal.NONE : r;
        }
    }

    /**
     * G407's count: UNKNOWN acts as 4 (PORT-MAP.md 6.3), and the count never reads below the queue. Every possession
     * decision uses this, so doubt keeps it high.
     */
    public int limitCount() {
        return countKnown ? Math.max(heldCount, queue.size()) : BallQueue.CAPACITY;
    }

    /** The re-home is turning the turret (PORT-MAP.md 6.6 row 4: it owns only the turret, never the goal). */
    public boolean rehomeOwnsTurret() {
        return rehome == Rehome.SEEK || rehome == Rehome.DETECT || rehome == Rehome.SET || rehome == Rehome.BACK_OFF;
    }

    /** Copies every field of {@code o}. */
    public void copyFrom(SuperState o) {
        goal = o.goal;
        mode = o.mode;
        index = o.index;
        gate = o.gate;
        fire = o.fire;
        aim = o.aim;
        lift = o.lift;
        shovel = o.shovel;
        shovelPose = o.shovelPose;
        zero = o.zero;
        rehome = o.rehome;
        rehomeTries = o.rehomeTries;
        for (int i = 0; i < JAM_COUNT; i++) {
            jam[i].copyFrom(o.jam[i]);
        }
        heldCount = o.heldCount;
        countKnown = o.countKnown;
        queue.copyFrom(o.queue);
        launchCount = o.launchCount;
        pocketLeft = o.pocketLeft;
        pocketRight = o.pocketRight;
        gateFault = o.gateFault;
        s2Fault = o.s2Fault;
        ehLost = o.ehLost;
        System.arraycopy(o.rangeLatch, 0, rangeLatch, 0, MECH_COUNT);
        System.arraycopy(o.refusal, 0, refusal, 0, GOAL_COUNT);
        ledFlags = o.ledFlags;
        rumbleFlags = o.rumbleFlags;
        feedWindowOpen = o.feedWindowOpen;
        ballFired = o.ballFired;
        firedPiece = o.firedPiece;
        firedTimeS = o.firedTimeS;
        ballStaged = o.ballStaged;
        gateKnown = o.gateKnown;
        gatePhaseRad = o.gatePhaseRad;
        gateRateRadPerS = o.gateRateRadPerS;
        hoodFeedbackValid = o.hoodFeedbackValid;
        hoodRad = o.hoodRad;
        hoodRateRadPerS = o.hoodRateRadPerS;
        liftKnown = o.liftKnown;
        liftM = o.liftM;
        liftSpeedMps = o.liftSpeedMps;
        turretZeroValid = o.turretZeroValid;
        turretZeroRad = o.turretZeroRad;
        liftZeroValid = o.liftZeroValid;
        liftZeroCounts = o.liftZeroCounts;
    }

    /** Writes every field in one fixed order (a fixed size: every array is written whole). */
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
        r.putByte((gateFault ? 1 : 0) | (s2Fault ? 2 : 0) | (ehLost ? 4 : 0));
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
