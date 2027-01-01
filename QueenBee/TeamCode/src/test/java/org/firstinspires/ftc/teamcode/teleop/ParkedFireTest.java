package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/** Parked by the forced park, AUTO_SCORE still asks to shoot, until the end cut. */
public class ParkedFireTest {
    @Test
    public void theForcedParkAsksForFireOnceParkedAndTheEndCutStopsIt() {
        TeleOpRig r = new TeleOpRig().play();
        r.step();
        ForcedPark park = r.intent().forcedPark();
        park.start(r.ctx.tS + 20.0 - ForcedPark.TELE_LENGTH_S);
        boolean fired = false;
        while (park.teleEndS() - r.ctx.tS > 1.0) {
            Requests q = r.step();
            if (q.forcedParkActive()) {
                r.pose(park.goalX(), park.goalY(), park.goalHeading()); // it arrives
                assertTrue("never asked short of the spot", q.parkedAtSpot || !q.fireAsked);
                fired |= q.parkedAtSpot && q.fireAsked && !q.fireHeld();
            }
        }
        assertTrue(fired);
        Requests end = r.runTo(park.teleEndS());
        assertTrue(!end.fireAsked || end.holdFire);
    }
}
