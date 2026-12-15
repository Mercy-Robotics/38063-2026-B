package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * The one prompt and stop rule of every FieldLab card (TEST-PLAN.md 8.2, the beta-prompt rule; M2-PLAN.md G7: a
 * FieldLab-local guard with the same rule until Queen Bee's beta prompts exist in M8).
 * <p>
 * KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard (FieldLab then follows Queen Bee's
 * {@code BetaPrompts} swap of M8). Deviation from the proposed signature, recorded in docs/m2/M2-REPORT.md "Review
 * fixes": the two gamepads are merged by {@link #buttons(Gamepad, Gamepad)} before {@link #update(long, int)}, and the
 * stall check is {@link #mustStop(long, double, double, double)} with the measured speed passed in.
 * <ul>
 *   <li><b>Start kinds</b> (TEST-PLAN.md 8.4): {@link Kind#READ} (nothing moves, one press starts it), {@link Kind#HAND}
 *       (robot unpowered, the person moves it), {@link Kind#STAND_BACK} (powered, a 3 s countdown after A, stand clear),
 *       {@link Kind#WALK_UP} (powered, hands on the robot, a 10 s countdown, the Driver Hub in hand as the stop).</li>
 *   <li><b>Place prompts:</b> "Robot on blocks? (A to confirm)" or "Floor test, user present? (A to confirm)".</li>
 *   <li><b>Buttons:</b> the two gamepads act as one ({@link #buttons(Gamepad, Gamepad)}, ARCHITECTURE.md 14.1: X, B,
 *       and BACK on either gamepad always stop). A confirms; X, B, and BACK always stop; any other button stops unless
 *       the card declares it as a key. Buttons held when the card starts are ignored until every button has been
 *       released once (so a gamepad bind press never counts), except X, B, and BACK, which stop at once.</li>
 *   <li><b>Power:</b> every power goes through {@link #clamp(double)}: zero unless running, then limited to 0.6 or the
 *       card's own clamp (0.4 for FL-09's turning part, {@link #TURN_CLAMP}). Zero power on every stop: the
 *       {@link Outputs} hook is called on the stop and on every later update.</li>
 *   <li><b>Floor runs:</b> the stall and frozen-localizer stop with Phase C's numbers ({@link #mustStop}: power at
 *       least {@link #STALL_POWER} for {@link #STALL_S} while the measured speed stays under the card's floor, or is
 *       unreadable).</li>
 * </ul>
 * The place prompt can be confirmed in INIT; nothing runs before START ({@link #begin(long)}), and a Stand-back or
 * Walk-up countdown starts only after both. Pure logic (time and buttons are passed in); the thin adapter is
 * {@link #buttons(Gamepad)}.
 */
public final class FieldLabGuard {
    /** The default power clamp of a moving card (TEST-PLAN.md 8.2). */
    public static final double DEFAULT_CLAMP = 0.6;
    /** FL-09's turning part (M2-PLAN.md 4.3). */
    public static final double TURN_CLAMP = 0.4;
    /** The stall stop's power (ARCHITECTURE.md 14.1, Phase C's numbers). */
    public static final double STALL_POWER = 0.3;
    /** The stall stop's time (ARCHITECTURE.md 14.1, Phase C's numbers). */
    public static final double STALL_S = 0.75;

    public static final String PROMPT_BLOCKS = "Robot on blocks? (A to confirm)";
    public static final String PROMPT_FLOOR = "Floor test, user present? (A to confirm)";

    /** Button bits ({@link #buttons(Gamepad)}); triggers count as pressed over half travel. */
    public static final int A = 1;
    public static final int B = 1 << 1;
    public static final int X = 1 << 2;
    public static final int Y = 1 << 3;
    public static final int BACK = 1 << 4;
    public static final int START = 1 << 5;
    public static final int GUIDE = 1 << 6;
    public static final int DPAD_UP = 1 << 7;
    public static final int DPAD_DOWN = 1 << 8;
    public static final int DPAD_LEFT = 1 << 9;
    public static final int DPAD_RIGHT = 1 << 10;
    public static final int LB = 1 << 11;
    public static final int RB = 1 << 12;
    public static final int LS = 1 << 13;
    public static final int RS = 1 << 14;
    public static final int LT = 1 << 15;
    public static final int RT = 1 << 16;
    public static final int TOUCHPAD = 1 << 17;
    /** X, B, and BACK: always stop. */
    public static final int STOP_KEYS = X | B | BACK;
    public static final int DPAD = DPAD_UP | DPAD_DOWN | DPAD_LEFT | DPAD_RIGHT;
    public static final double TRIGGER_PRESSED = 0.5;

    /** The start kind of a card or a step (Kinetic's one-person words, TEST-PLAN.md 8.4). */
    public enum Kind {
        READ(0.0, "Read"),
        HAND(0.0, "Hand"),
        STAND_BACK(3.0, "Stand-back"),
        WALK_UP(10.0, "Walk-up");

        public final double countdownS;
        public final String label;

        Kind(double countdownS, String label) {
            this.countdownS = countdownS;
            this.label = label;
        }
    }

    /** Where the card runs: no prompt, on blocks, or on the floor with the user present. */
    public enum Place {
        NONE(null),
        BLOCKS(PROMPT_BLOCKS),
        FLOOR(PROMPT_FLOOR);

        public final String prompt;

        Place(String prompt) {
            this.prompt = prompt;
        }
    }

    public enum State {
        /** Waiting for A on the place prompt. */
        CONFIRM,
        /** Confirmed (or no prompt) in INIT: waiting for START ({@link #begin(long)}). */
        READY,
        /** Confirmed; counting down (Stand-back, Walk-up). */
        COUNTDOWN,
        /** Running: powers pass the clamp. */
        RUNNING,
        /** Stopped for good: every power is zero. */
        STOPPED
    }

    /** Zeroes every output (the OpMode's devices). */
    public interface Outputs {
        void zeroAll();
    }

    private Kind kind;
    private Place place;
    private double clamp;
    private int declared;
    private final Outputs outputs;

    private State state;
    private long countdownEndNs;
    private long nowNs;
    private int last;
    private int pressedEdges;
    private boolean armed;
    private boolean begun;
    private String stopReason = "";
    private String question;
    private boolean answered;
    private boolean stallTiming;
    private long stallSinceNs;

    /**
     * @param kind the card's start kind
     * @param place the place prompt ({@link Place#NONE}: none)
     * @param declaredKeys the card's own keys (button bits); A and the stop keys need no declaring
     * @param outputs zeroes every output on a stop (may be null in tests)
     */
    public FieldLabGuard(Kind kind, Place place, int declaredKeys, Outputs outputs) {
        this.outputs = outputs;
        this.clamp = DEFAULT_CLAMP;
        configure(kind, place, declaredKeys);
    }

    /**
     * Re-arms the guard for a new step (a new start kind, place, or key set): back to the prompt, unless stopped. A
     * stopped guard stays stopped (restart the OpMode).
     */
    public void configure(Kind kind, Place place, int declaredKeys) {
        this.kind = kind;
        this.place = place;
        this.declared = declaredKeys & ~STOP_KEYS;
        if (state == State.STOPPED) {
            return;
        }
        state = place.prompt != null ? State.CONFIRM : afterConfirm();
        question = null;
        answered = false;
    }

    /** Sets the card's power clamp (default 0.6); a value outside (0, 1] is refused (the clamp is unchanged). */
    public void setClamp(double limit) {
        if (limit > 0.0 && limit <= 1.0) {
            clamp = limit;
        }
    }

    public double clampLimit() {
        return clamp;
    }

    private State afterConfirm() {
        if (!begun) {
            return State.READY;
        }
        if (kind.countdownS > 0.0) {
            countdownEndNs = nowNs + (long) (kind.countdownS * 1e9);
            return State.COUNTDOWN;
        }
        return State.RUNNING;
    }

    /**
     * START was pressed (the OpMode's {@code start()}): a confirmed guard goes to its countdown or runs; an unconfirmed
     * one keeps asking. Called once.
     */
    public State begin(long nowNs) {
        this.nowNs = nowNs;
        begun = true;
        if (state == State.READY) {
            state = afterConfirm();
        }
        return tick();
    }

    /**
     * One update with the time and the gamepad's buttons ({@link #buttons(Gamepad)}). Returns the state after it.
     */
    public State update(long nowNs, int buttons) {
        this.nowNs = nowNs;
        int edges = buttons & ~last;
        last = buttons;
        pressedEdges = 0;
        if (state == State.STOPPED) {
            zero();
            return state;
        }
        if ((buttons & STOP_KEYS) != 0) {
            stop(stopName(buttons) + " pressed");
            return state;
        }
        if (!armed) {
            if (buttons == 0) {
                armed = true;
            }
            return tick();
        }
        int other = buttons & ~(A | declared);
        if (other != 0) {
            stop("undeclared button " + name(other) + " pressed");
            return state;
        }
        pressedEdges = edges;
        if ((edges & A) != 0) {
            if (state == State.CONFIRM) {
                state = afterConfirm();
            } else if (question != null && !answered) {
                answered = true;
            }
        }
        return tick();
    }

    private State tick() {
        if (state == State.COUNTDOWN && nowNs - countdownEndNs >= 0) {
            state = State.RUNNING;
        }
        return state;
    }

    /** Stops for good with a reason: zero power now and on every later update. Repeated calls keep the first reason. */
    public void stop(String reason) {
        if (state != State.STOPPED) {
            state = State.STOPPED;
            stopReason = reason == null ? "" : reason;
        }
        zero();
    }

    private void zero() {
        if (outputs != null) {
            outputs.zeroAll();
        }
    }

    /** A power through the guard: zero unless running, else limited to the clamp. NaN gives zero. */
    public double clamp(double power) {
        if (state != State.RUNNING || Double.isNaN(power)) {
            return 0.0;
        }
        return Math.max(-clamp, Math.min(clamp, power));
    }

    /**
     * The floor-run stall and frozen-localizer stop (ARCHITECTURE.md 14.1 and KINETIC-PLAN.md G42, Phase C's numbers):
     * when the commanded power is at least {@link #STALL_POWER} and the measured speed stays under {@code minSpeed} (or
     * is not finite: a frozen or failed sensor) for {@link #STALL_S}, the guard stops with zero power. Call it every
     * running loop of a floor run with the power just commanded and the speed just measured (any unit, the same as
     * {@code minSpeed}). Returns true when the guard is stopped.
     */
    public boolean mustStop(long nowNs, double power, double speed, double minSpeed) {
        if (state == State.STOPPED) {
            return true;
        }
        boolean slow = Double.isNaN(speed) || Double.isInfinite(speed) || Math.abs(speed) < minSpeed;
        if (state != State.RUNNING || Math.abs(power) < STALL_POWER || !slow) {
            stallTiming = false;
            return false;
        }
        if (!stallTiming) {
            stallTiming = true;
            stallSinceNs = nowNs;
            return false;
        }
        if ((nowNs - stallSinceNs) / 1e9 >= STALL_S) {
            stop(String.format(java.util.Locale.US, "stall: power %.2f for %.2f s with speed %.1f under %.1f",
                    Math.abs(power), STALL_S, speed, minSpeed));
            return true;
        }
        return false;
    }

    /**
     * Asks the person a step question ("Pull the RS-485 cable, then A"): {@link #answered()} turns true on the next A
     * press. Outputs keep their own rule (the card decides what runs while it waits).
     */
    public void ask(String text) {
        question = text;
        answered = false;
    }

    /** True once A was pressed after {@link #ask(String)}; clears the question. */
    public boolean answered() {
        if (question != null && answered) {
            question = null;
            answered = false;
            return true;
        }
        return false;
    }

    /** The open question, or null. */
    public String question() {
        return question;
    }

    /** True when a declared key (or A) was newly pressed in the last update. */
    public boolean pressed(int key) {
        return (pressedEdges & key) != 0;
    }

    public State state() {
        return state;
    }

    public boolean running() {
        return state == State.RUNNING;
    }

    public boolean stopped() {
        return state == State.STOPPED;
    }

    public String stopReason() {
        return stopReason;
    }

    public Kind kind() {
        return kind;
    }

    public Place place() {
        return place;
    }

    /** Whole seconds left in the countdown (0 when not counting down). */
    public int secondsLeft() {
        if (state != State.COUNTDOWN) {
            return 0;
        }
        long left = countdownEndNs - nowNs;
        return left <= 0 ? 0 : (int) ((left + 999_999_999L) / 1_000_000_000L);
    }

    /** The guard's line for the screen: the prompt, the countdown, the question, or the stop reason. */
    public String statusLine() {
        switch (state) {
            case CONFIRM:
                return place.prompt;
            case READY:
                return place.prompt != null ? "Confirmed. Press START (X, B, or BACK stops)" : "Press START";
            case COUNTDOWN:
                return kind.label + ": stand clear, starting in " + secondsLeft() + " s (X, B, or BACK stops)";
            case STOPPED:
                return "STOPPED: " + stopReason + " (all power zero; restart the OpMode)";
            default:
                return question != null ? question : kind.label + ": running (X, B, or BACK stops)";
        }
    }

    private static String stopName(int buttons) {
        if ((buttons & X) != 0) {
            return "X";
        }
        if ((buttons & B) != 0) {
            return "B";
        }
        return "BACK";
    }

    /** The name of the lowest set button bit. */
    public static String name(int bits) {
        String[] names = {"A", "B", "X", "Y", "BACK", "START", "GUIDE", "D-pad up", "D-pad down", "D-pad left",
            "D-pad right", "LB", "RB", "left stick button", "right stick button", "LT", "RT", "touchpad"};
        for (int i = 0; i < names.length; i++) {
            if ((bits & (1 << i)) != 0) {
                return names[i];
            }
        }
        return "?";
    }

    /**
     * Both gamepads as one set of buttons (ARCHITECTURE.md 14.1: X, B, and BACK on either gamepad always stop; the other
     * buttons act the same from either pad, so a second person's pad never starts anything the first pad could not).
     */
    public static int buttons(Gamepad g1, Gamepad g2) {
        return merge(buttons(g1), buttons(g2));
    }

    /** Two gamepads' button bits as one set (pure; {@link #buttons(Gamepad, Gamepad)}). */
    public static int merge(int pad1, int pad2) {
        return pad1 | pad2;
    }

    /** The thin adapter: the gamepad's buttons as bits (null gamepad: none). */
    public static int buttons(Gamepad g) {
        if (g == null) {
            return 0;
        }
        int b = 0;
        b |= g.a ? A : 0;
        b |= g.b ? B : 0;
        b |= g.x ? X : 0;
        b |= g.y ? Y : 0;
        b |= g.back ? BACK : 0;
        b |= g.start ? START : 0;
        b |= g.guide ? GUIDE : 0;
        b |= g.dpad_up ? DPAD_UP : 0;
        b |= g.dpad_down ? DPAD_DOWN : 0;
        b |= g.dpad_left ? DPAD_LEFT : 0;
        b |= g.dpad_right ? DPAD_RIGHT : 0;
        b |= g.left_bumper ? LB : 0;
        b |= g.right_bumper ? RB : 0;
        b |= g.left_stick_button ? LS : 0;
        b |= g.right_stick_button ? RS : 0;
        b |= g.left_trigger > TRIGGER_PRESSED ? LT : 0;
        b |= g.right_trigger > TRIGGER_PRESSED ? RT : 0;
        b |= g.touchpad ? TOUCHPAD : 0;
        return b;
    }
}
