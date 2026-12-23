package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.io.HubInputs;

/**
 * Expansion Hub loss: its readings are stale, never data. While lost, the hub's mechanisms hold and their goals are
 * refused; the drive and the turret (Control Hub) keep working. The lift zero is lost with the hub, so the lift
 * re-zeros when it returns.
 */
public final class EhLossGuard {
    public enum Event { NONE, LOST, RESUMED }

    /** Fresh loops after the return before the readings count again. */
    public int settleLoops = 1;

    private boolean lost;
    private int freshLoops;
    private Event event = Event.NONE;
    private boolean everLost;

    public void update(HubInputs hub) {
        event = Event.NONE;
        boolean nowLost = hub == null || hub.ehLink != HubInputs.Link.LINK_OK || !hub.ehBulkOk;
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

    public void reset() {
        lost = false;
        freshLoops = 0;
        event = Event.NONE;
        everLost = false;
    }

    public boolean lost() {
        return lost;
    }

    /** Lost, or inside the settle loops after the return. */
    public boolean stale() {
        return lost || (everLost && freshLoops <= settleLoops);
    }

    public Event event() {
        return event;
    }

    public boolean liftZeroLost() {
        return event == Event.LOST;
    }

    public boolean rezeroLift() {
        return event == Event.RESUMED;
    }
}
