package org.firstinspires.ftc.teamcode.check;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;

/**
 * QB Gate Tuning, the pure program behind the thin SDK shell (PORT-MAP.md 6.5; M5-PLAN.md G30). Declared keys: A one
 * crank turn at the tuned rate; Y a slow quarter turn (to mark the phase); D-pad right three timed turns (the servo
 * rate from the S2 edges with balls aboard); LB a short indexer reverse; D-pad up and down the rate by
 * {@link #RATE_STEP_TURNS} turns/s. <b>The one button rule</b>: X, B, and BACK on either gamepad, and any undeclared
 * button, stop every output the same loop ({@link #stopKey}); A starts again. The tuned rate is stored in rad/s for
 * {@code Gate.SERVO_RATE_RAD_PER_S}. Pure, allocation-free.
 */
public final class GateTuningProgram {
    /** The keys this program uses (A is in every exempt set; X, B, BACK never are). */
    public static final int DECLARED = GamepadInputs.A | GamepadInputs.Y | GamepadInputs.DPAD_RIGHT
            | GamepadInputs.LEFT_BUMPER | GamepadInputs.DPAD_UP | GamepadInputs.DPAD_DOWN;
    /** Rate step per D-pad press (turns/s). */
    public static final double RATE_STEP_TURNS = 0.02;
    /** The slow quarter turn's power. */
    public static final double SLOW_POWER = 0.2;
    /** The short indexer reverse (s) and its power. */
    public static final double REVERSE_S = 0.15;
    public static final double REVERSE_POWER = -0.4;
    /** Timed turns per D-pad right. */
    public static final int TIMED_TURNS = 3;
    /** Each move stops after this many nominal turn times (every wait has a timeout). */
    public static final double TIMEOUT_FACTOR = 2.0;

    /** What the program does now. */
    public enum Action { IDLE, ONE_TURN, QUARTER, TIMED, REVERSE, STOPPED }

    private double rateTurnsPerS;
    private Action action = Action.IDLE;
    private double sinceS;
    private double durationS;
    private int lastButtons0;
    private int lastButtons1;
    private int edges;
    private double firstEdgeS = Double.NaN;
    private double lastEdgeS = Double.NaN;
    private double measuredTurnsPerS = Double.NaN;
    private double gatePower;
    private double indexerPower;

    /** Starts from the tuned rate ({@code Gate.SERVO_RATE_RAD_PER_S}). */
    public GateTuningProgram(double rateRadPerS) {
        rateTurnsPerS = rateRadPerS / (2.0 * Math.PI);
    }

    /**
     * True when this loop's buttons hold a stop key: X, B, or BACK on either pad, or any button outside
     * {@code declared} (A always exempt).
     */
    public static boolean stopKey(GamepadInputs g, int declared) {
        int allowed = (declared | GamepadInputs.A) & ~(GamepadInputs.X | GamepadInputs.B | GamepadInputs.BACK);
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            if ((g.buttons[p] & ~allowed) != 0) {
                return true;
            }
        }
        return false;
    }

    /** One loop: the buttons, the S2 edge (a ball through the gate), the time. */
    public void update(GamepadInputs g, double tS, boolean s2Edge) {
        int now = g.buttons[0] | g.buttons[1];
        int pressed = now & ~(lastButtons0 | lastButtons1);
        lastButtons0 = g.buttons[0];
        lastButtons1 = g.buttons[1];
        if (stopKey(g, DECLARED)) {
            stop();
            return;
        }
        if (action == Action.STOPPED) {
            if ((pressed & GamepadInputs.A) != 0) {
                action = Action.IDLE;
            }
            gatePower = 0.0;
            indexerPower = 0.0;
            return;
        }
        if (action == Action.IDLE) {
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
                start(Action.REVERSE, tS, REVERSE_S);
            } else if ((pressed & GamepadInputs.DPAD_UP) != 0) {
                rateTurnsPerS += RATE_STEP_TURNS;
            } else if ((pressed & GamepadInputs.DPAD_DOWN) != 0) {
                rateTurnsPerS = Math.max(RATE_STEP_TURNS, rateTurnsPerS - RATE_STEP_TURNS);
            }
        }
        gatePower = 0.0;
        indexerPower = 0.0;
        switch (action) {
            case ONE_TURN:
                gatePower = 1.0;
                break;
            case QUARTER:
                gatePower = SLOW_POWER;
                break;
            case TIMED:
                gatePower = 1.0;
                indexerPower = 0.6;
                if (s2Edge) {
                    edges++;
                    if (Double.isNaN(firstEdgeS)) {
                        firstEdgeS = tS;
                    }
                    lastEdgeS = tS;
                    if (edges > TIMED_TURNS) {
                        finishTimed();
                        gatePower = 0.0;
                        indexerPower = 0.0;
                    }
                }
                break;
            case REVERSE:
                indexerPower = REVERSE_POWER;
                break;
            default:
                break;
        }
        if (action != Action.IDLE && tS - sinceS >= durationS * (action == Action.TIMED ? TIMEOUT_FACTOR : 1.0)
                - 1e-9) {
            if (action == Action.TIMED) {
                finishTimed();
            }
            action = Action.IDLE;
            gatePower = 0.0;
            indexerPower = 0.0;
        }
    }

    private void finishTimed() {
        if (edges >= 2 && lastEdgeS > firstEdgeS) {
            measuredTurnsPerS = (edges - 1) / (lastEdgeS - firstEdgeS);
            rateTurnsPerS = measuredTurnsPerS;
        }
        action = Action.IDLE;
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

    /** The tuned rate (rad/s) to store in {@code Gate.SERVO_RATE_RAD_PER_S}. */
    public double rateRadPerS() {
        return rateTurnsPerS * 2.0 * Math.PI;
    }

    /** The rate the timed turns measured (turns/s), NaN before. */
    public double measuredTurnsPerS() {
        return measuredTurnsPerS;
    }
}
