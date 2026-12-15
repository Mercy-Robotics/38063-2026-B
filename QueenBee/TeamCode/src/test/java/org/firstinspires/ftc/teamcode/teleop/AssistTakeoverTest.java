package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.junit.Test;

/** PORT-MAP.md 6.6 row 6: a hard stick push takes over any assist (robot-centric until release) but never the forced park. */
public class AssistTakeoverTest {
    private static TeleOpRig scoring() {
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_TELEOP, new TestView().set("Assist.SCORE_SPOT_RANGE_M", 0.99));
        r.pose(1.0, 0.7, 0.0).play().step();
        r.rt(1.0).run(0.1);
        assertTrue(r.intent().assists().driving());
        return r;
    }

    @Test
    public void aHardPushTakesOverUntilRtIsReleased() {
        TeleOpRig r = scoring();
        r.sticks(0.9, 0, 0).run(0.1);
        assertTrue("0.1 s is not yet a takeover", r.intent().assists().driving());
        r.run(0.1);
        Assists a = r.intent().assists();
        assertTrue(a.takenOver());
        assertFalse(a.driving());
        assertSame(Assists.Kind.NONE, a.kind());
        assertSame(DriveOutputs.Source.STICKS, r.drive.source);
        // the stick let go, RT still held: still the driver's
        r.sticks(0, 0, 0).run(0.2);
        assertFalse(a.driving());
        // RT released and pressed again: the assist runs again
        r.rt(0).step();
        r.rt(1.0).step();
        assertTrue(a.driving());
    }

    @Test
    public void theTakeoverDrivesRobotCentric() {
        TeleOpRig r = scoring();
        r.pose(1.0, 0.7, Math.PI / 2);
        r.sticks(1.0, 0, 0).run(1.0);
        // robot-centric: a forward push drives the robot forward whatever the heading (all wheels the same sign)
        double p0 = r.drive.power(0);
        for (int i = 1; i < DriveOutputs.WHEELS; i++) {
            assertTrue(Math.signum(r.drive.power(i)) == Math.signum(p0));
        }
    }

    @Test
    public void aSoftPushDoesNotTakeOver() {
        TeleOpRig r = scoring();
        r.sticks(0.4, 0, 0).run(1.0);
        assertFalse(r.intent().assists().takenOver());
    }
}
