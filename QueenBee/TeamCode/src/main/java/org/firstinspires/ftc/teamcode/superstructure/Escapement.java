package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.SoftLimits;

/**
 * The escapement pads, on their own servo. The clamp must hold {@link #clampSettleS} before the finger clears the ball
 * (the crank may already turn: {@link #clampedWithin}) and stays on
 * until the gate is shut again (a stalled turn, a retry, and a fault included). {@link #releaseDelayS} later the pads
 * open and the next ball drops to the gate.
 */
public final class Escapement {
    /** CLAMPING: the command is still settling. RELEASING: the clamp still holds through the release delay. */
    public enum State { OPEN, CLAMPING, CLAMPED, RELEASING }

    /** From the open stop (rad). VERIFY */
    public double openRad = Math.toRadians(0.5);
    /** From the open stop (rad). */
    public double clampedRad = Math.toRadians(12.3);
    /** s */
    public double clampSettleS = 0.06;
    /** s */
    public double releaseDelayS = 0.03;

    private static final String[] NAMES = {"Escapement.CLAMPED_DEG"};

    private final Tunables tunables = new Tunables(NAMES);
    private State state = State.OPEN;
    private double sinceS;
    private boolean turned;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            clampedRad = Math.toRadians(tunables.get(0, Math.toDegrees(clampedRad)));
        }
    }

    public void reset() {
        state = State.OPEN;
        sinceS = 0.0;
        turned = false;
    }

    /**
     * @param clampAsked a shot is asked with a ball staged
     * @param gateShut {@link GateCrank#closed}
     */
    public void update(double tS, boolean clampAsked, boolean gateShut) {
        if (!gateShut) {
            // the gate is open or turning: the pads hold
            turned = true;
            if (state == State.OPEN) {
                state = State.CLAMPING;
                sinceS = tS;
            } else if (state == State.RELEASING) {
                state = State.CLAMPED; // the clamp command never left the pads
            }
            if (state == State.CLAMPING && tS - sinceS >= clampSettleS - 1e-9) {
                state = State.CLAMPED;
            }
            return;
        }
        if (turned) {
            turned = false;
            if (state == State.CLAMPING || state == State.CLAMPED) {
                state = State.RELEASING;
                sinceS = tS;
            }
        }
        switch (state) {
            case OPEN:
                if (clampAsked) {
                    state = State.CLAMPING;
                    sinceS = tS;
                    if (clampSettleS <= 1e-9) {
                        state = State.CLAMPED;
                    }
                }
                break;
            case CLAMPING:
                if (!clampAsked) {
                    state = State.OPEN;
                } else if (tS - sinceS >= clampSettleS - 1e-9) {
                    state = State.CLAMPED;
                }
                break;
            case CLAMPED:
                if (!clampAsked) {
                    state = State.OPEN;
                }
                break;
            case RELEASING:
            default:
                if (tS - sinceS >= releaseDelayS - 1e-9) {
                    state = State.OPEN;
                }
                break;
        }
    }

    public State state() {
        return state;
    }

    /** The gate may open. */
    public boolean clamped() {
        return state == State.CLAMPED;
    }

    /** The clamp is settled, or will be within {@code leadS}. */
    public boolean clampedWithin(double tS, double leadS) {
        return clamped() || state == State.CLAMPING && tS - sinceS + leadS >= clampSettleS - 1e-9;
    }

    /** The only state in which a ball can move past the pads. */
    public boolean open() {
        return state == State.OPEN;
    }

    public double commandRad() {
        return SoftLimits.escapementRad(state == State.OPEN ? openRad : clampedRad);
    }
}
