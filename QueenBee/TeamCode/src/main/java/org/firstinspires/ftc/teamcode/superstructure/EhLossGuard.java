package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.io.HubInputs;

/**
 * The Expansion Hub loss rules (ARCHITECTURE.md 7.2 "Expansion Hub lost"; M5-PLAN.md G29): M1's {@code HubBulk} sets
 * {@link HubInputs#ehLink} (QUARANTINE or LOST_FINAL) and {@code ehBulkOk}; this guard turns them into the one
 * superstructure rule, <b>stale, never data</b>:
 * <ul>
 *   <li>While lost, every EH-derived reading (lift, flywheel, intake, indexer, the shovel feedback) is {@link #stale}:
 *       no machine reads it as a position or a speed, zeroed encoders included, so nothing acts on them. The lift,
 *       flywheel, intake, indexer, and shovel go to safe holds and their goals are refused ({@link Refusal#EH_LOST});
 *       the drive and the turret (both on the Control Hub) keep working.</li>
 *   <li>On the loss the lift zero becomes UNKNOWN ({@link #liftZeroLost}, one loop).</li>
 *   <li>On the return (fresh EH data again), the flywheel resumes on its own (its target was never dropped) and the lift
 *       re-zeros after START ({@link #rezeroLift}, one loop). The dirty outputs are re-sent by {@code HubBulk} (M1),
 *       not here. The first loop of fresh data is still treated as stale ({@link #settleLoops}), so a reading taken
 *       across the return is never used.</li>
 * </ul>
 * Pure, allocation-free.
 */
public final class EhLossGuard {
    /** What changed this loop. */
    public enum Event { NONE, LOST, RESUMED }

    /** Fresh loops after the return before the EH readings count as data again. */
    public int settleLoops = 1;

    private boolean lost;
    private int freshLoops;
    private Event event = Event.NONE;
    private boolean everLost;
    private boolean finalLoss;

    /** Step 9 start: the hub link this loop. */
    public void update(HubInputs hub) {
        event = Event.NONE;
        boolean nowLost = hub == null || hub.ehLink != HubInputs.Link.LINK_OK || !hub.ehBulkOk;
        finalLoss = hub != null && hub.ehLink == HubInputs.Link.LOST_FINAL;
        if (nowLost && !lost) {
            event = Event.LOST;
            everLost = true;
        } else if (!nowLost && lost) {
            event = Event.RESUMED;
            freshLoops = 0;
        }
        if (!nowLost) {
            freshLoops++;
        }
        lost = nowLost;
    }

    /** A new OpMode. */
    public void reset() {
        lost = false;
        freshLoops = 0;
        event = Event.NONE;
        everLost = false;
        finalLoss = false;
    }

    /** EH_LOST (QUARANTINE or LOST_FINAL, or the EH bulk read failed this loop). */
    public boolean lost() {
        return lost;
    }

    /** Every EH-derived reading is stale this loop: lost, or inside the settle loops after the return. */
    public boolean stale() {
        return lost || (everLost && freshLoops <= settleLoops);
    }

    /** The probe gave up: lost for the rest of the OpMode ({@code EH_LOST_FINAL}). */
    public boolean finalLoss() {
        return finalLoss;
    }

    public Event event() {
        return event;
    }

    /** The loss started this loop: the lift zero becomes UNKNOWN. */
    public boolean liftZeroLost() {
        return event == Event.LOST;
    }

    /** The EH came back this loop: the lift re-zeros after START. */
    public boolean rezeroLift() {
        return event == Event.RESUMED;
    }
}
