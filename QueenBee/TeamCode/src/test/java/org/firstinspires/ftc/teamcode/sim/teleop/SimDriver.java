package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.sim.GamepadIOSim;

import java.util.SplittableRandom;

/**
 * The sim's human driver (M5-PLAN.md 8 SIM; TEST-PLAN.md 6.6): a {@link DriverPolicy} decides what the driver wants,
 * and this class turns it into button presses and stick pushes on {@link GamepadIOSim}'s scripted pads, and nothing
 * else: no robot state is ever written. Which control does a job comes from the robot's own table
 * ({@link SimBindings}), looked up for the current TeleOp mode and phase.
 *
 * <p>Human limits, seeded: every change of intent reaches the pad {@link #REACTION_S} later, plus or minus
 * {@link #REACTION_JITTER_S} (one draw per change; changes keep their order), and every stick that is pushed carries
 * {@link #STICK_NOISE} (sigma) of noise, drawn each loop. A stick the driver lets go reads exactly 0. Triggers are
 * pressed fully. All values [est].
 *
 * <p>Fixed storage, no allocation per loop after the first lookups of each job.
 */
public final class SimDriver {
    /** Reaction time (s) and its seeded spread [est, TEST-PLAN.md 6.6]. */
    public static final double REACTION_S = 0.25;
    public static final double REACTION_JITTER_S = 0.05;
    /** Stick noise sigma, as a share of full scale [est]. */
    public static final double STICK_NOISE = 0.05;
    /** A press is held this long (s). */
    public static final double PRESS_S = 0.10;
    /** A timed hold is held this much past its time (s). */
    public static final double HOLD_MARGIN_S = 0.25;
    static final int QUEUE = 64;
    static final int TIMERS = 16;

    private final GamepadInputs pad;
    private final SimBindings bindings;
    private final SplittableRandom rng;
    private String mode = "AUTO_SCORE";
    private boolean init = true;

    // what the driver wants now
    private final int[] wantButtons = new int[GamepadInputs.PADS];
    private final double[] wantLt = new double[GamepadInputs.PADS];
    private final double[] wantRt = new double[GamepadInputs.PADS];
    private double wantFwd;
    private double wantLeft;
    private double wantTurn;
    private boolean dirty;

    // intents on their way to the hands
    private final long[] qAt = new long[QUEUE];
    private final int[][] qButtons = new int[QUEUE][GamepadInputs.PADS];
    private final double[][] qLt = new double[QUEUE][GamepadInputs.PADS];
    private final double[][] qRt = new double[QUEUE][GamepadInputs.PADS];
    private final double[] qFwd = new double[QUEUE];
    private final double[] qLeft = new double[QUEUE];
    private final double[] qTurn = new double[QUEUE];
    private final long[] qMade = new long[QUEUE];
    private int qHead;
    private int qCount;
    private long lastAt = Long.MIN_VALUE;

    // what the hands do now
    private final int[] handButtons = new int[GamepadInputs.PADS];
    private final double[] handLt = new double[GamepadInputs.PADS];
    private final double[] handRt = new double[GamepadInputs.PADS];
    private double handFwd;
    private double handLeft;
    private double handTurn;

    // timed releases (a press, a 1 s hold)
    private final SimBindings.Binding[] timerJob = new SimBindings.Binding[TIMERS];
    private final long[] timerAt = new long[TIMERS];

    /** Intent changes made, and intents that reached the pad (tests). */
    public long intents;
    public long applied;
    /** The delay of the last intent that reached the pad (ns, tests). */
    public long lastDelayNs;
    private long nowNs;

    public SimDriver(GamepadIOSim pads, SimBindings bindings, long seed) {
        this.pad = pads.script;
        this.bindings = bindings;
        this.rng = new SplittableRandom(seed);
    }

    public SimBindings bindings() {
        return bindings;
    }

    /** The TeleOp mode the driver believes the robot is in (picks the PLAY rows). */
    public void mode(String teleOpMode) {
        mode = teleOpMode;
    }

    public String mode() {
        return mode;
    }

    /** INIT rows (true) or PLAY rows (false). */
    public void initPhase(boolean on) {
        init = on;
    }

    /** The row of {@code job} now; null when no control does it in this mode and phase. */
    public SimBindings.Binding binding(String job) {
        return init ? bindings.init(job) : bindings.play(mode, job);
    }

    /** Holds the control of {@code job} (from now on). Returns false when no control does it here. */
    public boolean hold(String job) {
        return set(binding(job), true);
    }

    /** Lets go of the control of {@code job}. */
    public boolean release(String job) {
        return set(binding(job), false);
    }

    /** True while the driver means to hold {@code job}. */
    public boolean holding(String job) {
        SimBindings.Binding b = binding(job);
        if (b == null) {
            return false;
        }
        switch (b.axis) {
            case LEFT_TRIGGER:
                return wantLt[b.pad] > 0.0;
            case RIGHT_TRIGGER:
                return wantRt[b.pad] > 0.0;
            case BUTTON:
                return (wantButtons[b.pad] & b.bit) == b.bit;
            default:
                return false;
        }
    }

    /** A press: down now, up {@link #PRESS_S} later. */
    public boolean press(String job) {
        return holdFor(job, PRESS_S);
    }

    /** A timed hold (1 s mode picks, the INIT confirm): held its row's time plus a margin, then let go. */
    public boolean holdTimed(String job) {
        SimBindings.Binding b = binding(job);
        return b != null && holdFor(job, Math.max(PRESS_S, b.holdS + HOLD_MARGIN_S));
    }

    /** Holds {@code job} for {@code seconds} of intent time. */
    public boolean holdFor(String job, double seconds) {
        SimBindings.Binding b = binding(job);
        if (!set(b, true)) {
            return false;
        }
        for (int i = 0; i < TIMERS; i++) {
            if (timerJob[i] == null || timerJob[i] == b) {
                timerJob[i] = b;
                timerAt[i] = nowNs + (long) (seconds * 1e9);
                return true;
            }
        }
        throw new IllegalStateException("too many timed holds");
    }

    /** True while a timed hold of {@code job} is running. */
    public boolean timed(String job) {
        SimBindings.Binding b = binding(job);
        for (int i = 0; i < TIMERS; i++) {
            if (timerJob[i] != null && timerJob[i] == b) {
                return true;
            }
        }
        return false;
    }

    /** The sticks (robot-centric meaning: forward, left, counter-clockwise turn; -1 to 1). */
    public void sticks(double forward, double left, double turnCcw) {
        double f = clamp(forward);
        double l = clamp(left);
        double t = clamp(turnCcw);
        if (f != wantFwd || l != wantLeft || t != wantTurn) {
            wantFwd = f;
            wantLeft = l;
            wantTurn = t;
            dirty = true;
        }
    }

    /** Lets go of every control. */
    public void releaseAll() {
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            if (wantButtons[p] != 0 || wantLt[p] != 0.0 || wantRt[p] != 0.0) {
                dirty = true;
            }
            wantButtons[p] = 0;
            wantLt[p] = 0.0;
            wantRt[p] = 0.0;
        }
        for (int i = 0; i < TIMERS; i++) {
            timerJob[i] = null;
        }
        sticks(0.0, 0.0, 0.0);
    }

    private boolean set(SimBindings.Binding b, boolean down) {
        if (b == null) {
            return false;
        }
        switch (b.axis) {
            case LEFT_TRIGGER: {
                double v = down ? 1.0 : 0.0;
                dirty |= wantLt[b.pad] != v;
                wantLt[b.pad] = v;
                break;
            }
            case RIGHT_TRIGGER: {
                double v = down ? 1.0 : 0.0;
                dirty |= wantRt[b.pad] != v;
                wantRt[b.pad] = v;
                break;
            }
            case BUTTON: {
                int before = wantButtons[b.pad];
                wantButtons[b.pad] = down ? before | b.bit : before & ~b.bit;
                dirty |= wantButtons[b.pad] != before;
                break;
            }
            default:
                return false;                            // sticks go through sticks()
        }
        return true;
    }

    /** The sim time the policy decides at (call before the policy, each loop): timed holds count from it. */
    public void now(long now) {
        nowNs = now;
    }

    /**
     * Once per robot loop, before it, at sim time {@code now}: ends due timed holds, sends a changed intent on its way
     * (reaction time), lands every intent that is due, and writes the pads.
     */
    public void update(long now) {
        nowNs = now;
        for (int i = 0; i < TIMERS; i++) {
            if (timerJob[i] != null && now >= timerAt[i]) {
                set(timerJob[i], false);
                timerJob[i] = null;
            }
        }
        if (dirty) {
            enqueue(now);
            dirty = false;
        }
        while (qCount > 0 && qAt[qHead] <= now) {
            int i = qHead;
            for (int p = 0; p < GamepadInputs.PADS; p++) {
                handButtons[p] = qButtons[i][p];
                handLt[p] = qLt[i][p];
                handRt[p] = qRt[i][p];
            }
            handFwd = qFwd[i];
            handLeft = qLeft[i];
            handTurn = qTurn[i];
            qHead = (qHead + 1) % QUEUE;
            qCount--;
            applied++;
            lastDelayNs = now - qMade[i];
        }
        write();
    }

    private void enqueue(long now) {
        if (qCount == QUEUE) {
            qHead = (qHead + 1) % QUEUE;                  // the oldest, never-felt intent is overtaken
            qCount--;
        }
        double delay = REACTION_S + REACTION_JITTER_S * (2.0 * rng.nextDouble() - 1.0);
        long at = Math.max(lastAt, now + (long) (delay * 1e9));
        lastAt = at;
        int i = (qHead + qCount) % QUEUE;
        qAt[i] = at;
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            qButtons[i][p] = wantButtons[p];
            qLt[i][p] = wantLt[p];
            qRt[i][p] = wantRt[p];
        }
        qFwd[i] = wantFwd;
        qLeft[i] = wantLeft;
        qTurn[i] = wantTurn;
        qMade[i] = now;
        qCount++;
        intents++;
    }

    private void write() {
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            pad.buttons[p] = handButtons[p];
            pad.leftTrigger[p] = handLt[p];
            pad.rightTrigger[p] = handRt[p];
            pad.leftY[p] = 0.0;
            pad.leftX[p] = 0.0;
            pad.rightX[p] = 0.0;
            pad.rightY[p] = 0.0;
        }
        // gamepad 1 sticks (SDK sense: up is negative y, right is positive x)
        pad.leftY[0] = -noisy(handFwd);
        pad.leftX[0] = -noisy(handLeft);
        pad.rightX[0] = -noisy(handTurn);
    }

    private double noisy(double v) {
        if (v == 0.0) {
            return 0.0;
        }
        return clamp(v + STICK_NOISE * gaussian());
    }

    private double gaussian() {
        double u1 = Math.max(1e-300, rng.nextDouble());
        double u2 = rng.nextDouble();
        return StrictMath.sqrt(-2.0 * StrictMath.log(u1)) * StrictMath.cos(2.0 * StrictMath.PI * u2);
    }

    private static double clamp(double v) {
        if (Double.isNaN(v)) {
            return 0.0;
        }
        return Math.max(-1.0, Math.min(1.0, v));
    }

    /** The intents not yet felt (tests). */
    public int pending() {
        return qCount;
    }
}
