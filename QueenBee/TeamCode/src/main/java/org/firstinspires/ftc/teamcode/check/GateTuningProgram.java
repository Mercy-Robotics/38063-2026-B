package org.firstinspires.ftc.teamcode.check;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;

/**
 * The QB Gate Tuning program. A: one crank turn at the tuned rate. Y: a slow quarter turn, to mark the phase. D-pad
 * right: timed turns that measure the rate from the S2 edges with balls aboard. LB: a short indexer reverse. D-pad up
 * and down: the rate. Any stop key ({@link #stopKey}) turns every output off in the same loop, and A starts again.
 */
public final class GateTuningProgram {
    public static final int DECLARED = GamepadInputs.A | GamepadInputs.Y | GamepadInputs.DPAD_RIGHT
            | GamepadInputs.LEFT_BUMPER | GamepadInputs.DPAD_UP | GamepadInputs.DPAD_DOWN;
    /** Rate step per D-pad press (turns/s). */
    public static final double RATE_STEP_TURNS = 0.02;
    public static final double SLOW_POWER = 0.2;
    /** The short indexer reverse (s). */
    public static final double REVERSE_S = 0.15;
    public static final double REVERSE_POWER = -0.4;
    /** This many reverses in a row, then none for {@link #REVERSE_PAUSE_S}: each may be a stall. */
    public static final int REVERSES = 3;
    public static final double REVERSE_PAUSE_S = 2.0;
    /** The timed run ends after this long at any rate: the indexer runs in it (s). */
    public static final double TIMED_MAX_S = 3.0;
    public static final int TIMED_TURNS = 3;
    /** The timed turns stop after this many nominal times. */
    public static final double TIMEOUT_FACTOR = 2.0;

    public enum Action { IDLE, ONE_TURN, QUARTER, TIMED, REVERSE, STOPPED }

    private double rateTurnsPerS;
    private Action action = Action.IDLE;
    private double sinceS;
    private double durationS;
    private int lastButtons;
    private int edges;
    private int reverses;
    private double reverseEndS = Double.NEGATIVE_INFINITY;
    private double firstEdgeS = Double.NaN;
    private double lastEdgeS = Double.NaN;
    private double measuredTurnsPerS = Double.NaN;
    private double gatePower;
    private double indexerPower;

    public GateTuningProgram(double rateRadPerS) {
        rateTurnsPerS = rateRadPerS / (2.0 * Math.PI);
    }

    /** X, B, BACK, or any button outside {@code declared} on either pad (A is always allowed). */
    public static boolean stopKey(GamepadInputs g, int declared) {
        int allowed = (declared | GamepadInputs.A) & ~(GamepadInputs.X | GamepadInputs.B | GamepadInputs.BACK);
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            if ((g.buttons[p] & ~allowed) != 0) {
                return true;
            }
        }
        return false;
    }

    /** {@code s2Edge}: a ball passed the gate this loop. */
    public void update(GamepadInputs g, double tS, boolean s2Edge) {
        int now = g.buttons[0] | g.buttons[1];
        int pressed = now & ~lastButtons;
        lastButtons = now;
        gatePower = 0.0;
        indexerPower = 0.0;
        if (stopKey(g, DECLARED)) {
            stop();
            return;
        }
        if (action == Action.STOPPED) {
            if ((pressed & GamepadInputs.A) != 0) {
                action = Action.IDLE;
            }
            return;
        }
        if (action == Action.IDLE) {
            keys(pressed, tS);
        }
        if (action == Action.IDLE) {
            return;
        }
        boolean timed = action == Action.TIMED;
        if (timed && s2Edge) {
            edges++;
            if (Double.isNaN(firstEdgeS)) {
                firstEdgeS = tS;
            }
            lastEdgeS = tS;
        }
        boolean timeUp = tS - sinceS >= (timed ? Math.min(TIMED_MAX_S, durationS * TIMEOUT_FACTOR) : durationS) - 1e-9;
        if (timeUp || timed && s2Edge && edges > TIMED_TURNS) {
            if (timed && edges >= 2 && lastEdgeS > firstEdgeS) {
                measuredTurnsPerS = (edges - 1) / (lastEdgeS - firstEdgeS);
                rateTurnsPerS = measuredTurnsPerS;
            }
            action = Action.IDLE;
        } else if (action == Action.REVERSE) {
            indexerPower = REVERSE_POWER;
        } else {
            gatePower = action == Action.QUARTER ? SLOW_POWER : 1.0;
            indexerPower = timed ? 0.6 : 0.0;
        }
    }

    private void keys(int pressed, double tS) {
        if ((pressed & GamepadInputs.A) != 0) {
            start(Action.ONE_TURN, tS, 1.0 / Math.max(1e-3, rateTurnsPerS));
        } else if ((pressed & GamepadInputs.Y) != 0) {
            start(Action.QUARTER, tS, 0.25 / Math.max(1e-3, rateTurnsPerS * SLOW_POWER));
        } else if ((pressed & GamepadInputs.DPAD_RIGHT) != 0) {
            start(Action.TIMED, tS, TIMED_TURNS / Math.max(1e-3, rateTurnsPerS));
            edges = 0;
            firstEdgeS = Double.NaN;
            lastEdgeS = Double.NaN;
        } else if ((pressed & GamepadInputs.LEFT_BUMPER) != 0) {
            if (tS - reverseEndS >= REVERSE_PAUSE_S) {
                reverses = 0;
            }
            if (reverses < REVERSES) {
                reverses++;
                reverseEndS = tS + REVERSE_S;
                start(Action.REVERSE, tS, REVERSE_S);
            }
        } else if ((pressed & GamepadInputs.DPAD_UP) != 0) {
            rateTurnsPerS += RATE_STEP_TURNS;
        } else if ((pressed & GamepadInputs.DPAD_DOWN) != 0) {
            rateTurnsPerS = Math.max(RATE_STEP_TURNS, rateTurnsPerS - RATE_STEP_TURNS);
        }
    }

    private void start(Action a, double tS, double d) {
        action = a;
        sinceS = tS;
        durationS = d;
    }

    /** Every output off now; A starts again. */
    public void stop() {
        action = Action.STOPPED;
        gatePower = 0.0;
        indexerPower = 0.0;
    }

    public Action action() {
        return action;
    }

    public double gatePower() {
        return gatePower;
    }

    public double indexerPower() {
        return indexerPower;
    }

    public double rateRadPerS() {
        return rateTurnsPerS * 2.0 * Math.PI;
    }

    /** From the timed turns (turns/s); NaN before. */
    public double measuredTurnsPerS() {
        return measuredTurnsPerS;
    }
}
