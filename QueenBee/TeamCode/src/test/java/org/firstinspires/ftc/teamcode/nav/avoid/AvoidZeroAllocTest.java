package org.firstinspires.ftc.teamcode.nav.avoid;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/**
 * The rule avoider allocates nothing per loop (AUTONOMY.md 8; ARCHITECTURE.md 5.7), over every rule: three tracks that
 * close in, touch, and pin us, a stationary defender, the HIVE slide, push-out and legs, lost trust, and the back-off.
 * Measured the {@code ZeroAllocTest} way: warm up, then windows; the first window that allocates nothing counts.
 */
public class AvoidZeroAllocTest {
    private static final int WARM_UP = 4_000;
    private static final int WINDOW = 4_000;
    private static final int MAX_WINDOWS = 6;

    private final RobotState s = new RobotState();
    private final WorldTable w = new WorldTable();
    private final RuleAvoider a = new RuleAvoider(null);
    private final AvoidResult r = new AvoidResult();
    private int k;

    private void loop() {
        int phase = (k / 200) % 6;
        double f = (k % 200) / 200.0;
        s.poseValid = phase != 4;
        s.loc.trust = phase == 5 ? Trust.LOST : Trust.LOCKED;
        s.headingRad = 0.3 * f;
        s.vxMPerS = phase == 2 ? 0.0 : 0.3;
        if (phase < 3) {
            s.xM = 0.6;
            s.yM = 0.5;
        } else {
            s.xM = StaticKeepOuts.legX(0) + 0.1 + 0.4 * f;
            s.yM = StaticKeepOuts.legY(0) + 0.1;
        }
        w.robotCount = 3;
        for (int i = 0; i < 3; i++) {
            w.robotX[i] = 0.6 + 0.55 + (phase == 0 ? 0.8 * (1.0 - f) : 0.0) + 0.02 * i;
            w.robotY[i] = 0.5 + 0.3 * (i - 1);
            w.robotVx[i] = -0.5 * i;
            w.robotRadius[i] = 0.3;
            w.robotKind[i] = i == 0 ? TrackKind.PARTNER : TrackKind.OPPONENT;
            w.robotConf[i] = 1.0;
            w.robotStationaryS[i] = i == 2 ? 5.0 : 0.0;
        }
        a.filter(s, w, k * 0.02, 0.4 * Math.cos(k * 0.01), 0.4 * Math.sin(k * 0.01), 0.5, r);
        k++;
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    @Test
    public void filterAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        loops(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> loops(WINDOW), MAX_WINDOWS, windows);
        System.out.println("AVOID-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops,"
                + " back-offs " + a.backoffs());
        assertEquals("bytes per " + WINDOW + " loops", 0L, best);
    }
}
