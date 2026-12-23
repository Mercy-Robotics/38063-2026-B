package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;

public class LegEndTest {
    private static final double DT = 0.02;

    @Test
    public void arrivesAfterSettlingInsideEveryWindow() {
        LegEnd leg = new LegEnd();
        leg.start(1.0, 2.0, 0.5, 10.0, 5.0);
        double t = 10.0;
        assertEquals(LegEnd.State.RUNNING, leg.update(0.5, 2.0, 0.5, 0.5, 0, 0, t));
        int loops = 0;
        LegEnd.State s;
        do {
            t += DT;
            loops++;
            s = leg.update(1.005, 2.003, 0.5 + 0.01, 0.01, 0.0, 0.01, t);
        } while (s == LegEnd.State.RUNNING && loops < 100);
        assertEquals(LegEnd.State.ARRIVED, s);
        // Inside from the first of these loops; arrival needs SETTLE_S on the loop clock (5 loops at 20 ms, plus the first).
        assertEquals(6, loops);
    }

    @Test
    public void movingTurningOrMisalignedNeverArrives() {
        double[][] cases = {
                {1.0, 2.0, 0.5, 0.05, 0.0, 0.0},     // too fast
                {1.0, 2.0, 0.5, 0.0, 0.0, 0.2},      // turning
                {1.0, 2.0, 0.6, 0.0, 0.0, 0.0},      // heading off by 5.7 deg
                {1.02, 2.0, 0.5, 0.0, 0.0, 0.0},     // 20 mm away
        };
        for (double[] c : cases) {
            LegEnd leg = new LegEnd();
            leg.start(1.0, 2.0, 0.5, 0.0, 100.0);
            double t = 0;
            for (int i = 0; i < 50; i++) {
                t += DT;
                assertEquals(LegEnd.State.RUNNING, leg.update(c[0], c[1], c[2], c[3], c[4], c[5], t));
            }
        }
    }

    @Test
    public void leavingTheWindowRestartsTheSettleTime() {
        LegEnd leg = new LegEnd();
        leg.start(0, 0, 0, 0, 100);
        double t = 0;
        for (int i = 0; i < 4; i++) {
            t += DT;
            leg.update(0, 0, 0, 0, 0, 0, t);
        }
        t += DT;
        leg.update(0.05, 0, 0, 0, 0, 0, t);           // knocked out
        int loops = 0;
        while (leg.update(0, 0, 0, 0, 0, 0, t += DT) == LegEnd.State.RUNNING) {
            loops++;
        }
        assertEquals(5, loops);
    }

    @Test
    public void theBudgetIsOnTheLoopClock() {
        LegEnd leg = new LegEnd();
        leg.start(5, 5, 0, 1.0, 0.5);
        assertEquals(LegEnd.State.RUNNING, leg.update(0, 0, 0, 1, 0, 0, 1.5));
        assertEquals(LegEnd.State.TIMED_OUT, leg.update(0, 0, 0, 1, 0, 0, 1.52));
        assertEquals(LegEnd.State.TIMED_OUT, leg.update(5, 5, 0, 0, 0, 0, 1.6));
        leg.start(5, 5, 0, 2.0, 0.5);
        assertEquals(LegEnd.State.RUNNING, leg.state());
    }

    @Test
    public void noLegDecisionReadsPedroBusyOrPedroTimeouts() throws Exception {
        File drive = new File(SimFiles.teamMainDir(), "drive");
        for (String name : new String[]{"LegEnd.java", "PedroBridge.java"}) {
            String code = SimFiles.code(SimFiles.read(new File(drive, name)));
            assertTrue(name + " calls isBusy()", !code.matches("(?s).*\\.isBusy\\s*\\(.*"));
            assertTrue(name + " reads a Pedro timeout", !code.matches("(?s).*(timeoutCondition|timeoutConstraint|atParametricEnd).*"));
        }
    }
}
