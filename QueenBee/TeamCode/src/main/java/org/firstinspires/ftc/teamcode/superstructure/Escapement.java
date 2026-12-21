package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.SoftLimits;

/**
 * The indexer's escapement pads (the approved CAD of 2026-12-20, option B): their own Axon MINI MK2 through SPM out 4
 * on CH servo 4, apart from the gate crank, so the gate servo no longer moves the pads. Seen from in front of the robot
 * (looking -x) the pads rest open on the 0 deg stop and clamp on the 12.81 deg stop (clockwise); every command stays
 * 0.5 deg inside a stop ({@code SoftLimits.escapementRad}): open 0.5 deg, clamped 12.3 deg. The order around each gate
 * turn ({@link FireMachine}):
 * <ol>
 *   <li>a shot that is asked, with a ball staged at the gate, asks for the clamp; the crank starts only once
 *       {@link #clamped()}, that is after the clamp command has held {@link #clampSettleS} (the pads' travel);</li>
 *   <li>the pads stay clamped while the gate is not shut: a turn, its slow finish, the recovery reverse and retry, a turn
 *       halted part way, and a gate fault;</li>
 *   <li>once the gate shuts after a turn, the pads release after {@link #releaseDelayS} (a release that always runs
 *       to OPEN, so the next ball drops to the gate before the next clamp); an ask dropped before a turn opens them at
 *       once.</li>
 * </ol>
 * {@link #reset} (INIT) leaves it OPEN; INIT and a stop send nothing ({@code IndexerOutputs.safe}, decision 16), so the
 * first command after START is the open one unless a shot is already asked. {@code subsystems.Indexer} turns the pad
 * angle into the servo position through the Axon's programmed range. The start values below match
 * {@code QbTuning.Escapement} ({@code EscapementTest}); the loop reads them through the tuning view (degrees there,
 * radians here: the superstructure is SI). Driven on the loop clock. Pure, allocation-free.
 */
public final class Escapement {
    /**
     * OPEN: the open command. CLAMPING: the clamp command, still settling. CLAMPED: settled. RELEASING: the gate shut
     * after a turn and the clamp command holds through the release delay.
     */
    public enum State { OPEN, CLAMPING, CLAMPED, RELEASING }

    // ------------------------------------------------------------------------------------------- tunables (Escapement.*)
    /** Pads open (rad from the open stop): 0.5 deg. */
    public double openRad = Math.toRadians(0.5);
    /** Pads clamped (rad from the open stop): 12.3 deg. */
    public double clampedRad = Math.toRadians(12.3);
    /** The clamp holds this long before the gate may open (s) [TUNE]. */
    public double clampSettleS = 0.06;
    /** The pads release this long after the gate shuts (s) [TUNE]. */
    public double releaseDelayS = 0.03;

    private static final String[] NAMES = {
            "Escapement.OPEN_DEG", "Escapement.CLAMPED_DEG", "Escapement.CLAMP_SETTLE_S", "Escapement.RELEASE_DELAY_S"};

    private int[] slots;
    private State state = State.OPEN;
    private double sinceS;
    private boolean turned;

    /** Looks the tunable slots up once (setup). */
    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    /** Reads the bound tunables (each loop; allocation-free). */
    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        openRad = Math.toRadians(Superstructure.read(v, slots[0], Math.toDegrees(openRad)));
        clampedRad = Math.toRadians(Superstructure.read(v, slots[1], Math.toDegrees(clampedRad)));
        clampSettleS = Superstructure.read(v, slots[2], clampSettleS);
        releaseDelayS = Superstructure.read(v, slots[3], releaseDelayS);
    }

    /** A new OpMode (INIT): open, nothing pending. */
    public void reset() {
        state = State.OPEN;
        sinceS = 0.0;
        turned = false;
    }

    /**
     * One loop.
     *
     * @param tS          loop time (s)
     * @param clampAsked  a shot is asked with a ball staged at the gate (the fire machine wants the pads clamped)
     * @param gateShut    the gate crank is shut ({@code GateCrank.closed()}: IDLE with the finger closed)
     */
    public void update(double tS, boolean clampAsked, boolean gateShut) {
        if (!gateShut) {
            // the gate is open or turning: the pads hold (the crank starts only once they are clamped)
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
            // the gate shut after a turn: release, so the next ball drops to the gate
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

    /** The clamp command has held its settle time: the gate may open. */
    public boolean clamped() {
        return state == State.CLAMPED;
    }

    /** The pads are commanded open (the only state in which a ball can move past them). */
    public boolean open() {
        return state == State.OPEN;
    }

    /** This loop's pad angle (rad from the open stop), inside the soft limits. */
    public double commandRad() {
        return SoftLimits.escapementRad(state == State.OPEN ? openRad : clampedRad);
    }
}
