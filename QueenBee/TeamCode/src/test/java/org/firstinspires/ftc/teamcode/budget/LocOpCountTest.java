package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.localization.LocFixtures;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.TagUpdate;
import org.junit.Test;

/** Per loop at most one tag solve (3 iterations, 8 tags), one vision update, one anchor, 4 wall updates, and one IMU update. */
public class LocOpCountTest {
    @Test
    public void perLoopCountsStayInsideTheirLimits() {
        LocFixtures.Bench b = new LocFixtures.Bench();
        int solved = 0;
        for (int k = 0; k < 2_000; k++) {
            b.prepare();
            b.run();
            QbLocalizer loc = b.localizer();
            TagUpdate.Out t = loc.tagOut();
            assertTrue(t.solves <= 1);
            if (t.solves == 1) {
                solved++;
                assertTrue("tags " + t.tagsSolved, t.tagsSolved <= 8);
                if (t.iterations > 0) {
                    assertEquals(3, t.iterations);
                }
            }
            assertTrue(loc.lastVisionCalls() <= 1);
            assertTrue(loc.lastAnchorUpdates() <= 1);
            assertTrue(loc.lastRangeUpdates() <= 4);
            assertTrue(loc.lastImuUpdates() <= 1);
        }
        assertTrue("the scenario solves frames: " + solved, solved > 1_000);
    }
}
