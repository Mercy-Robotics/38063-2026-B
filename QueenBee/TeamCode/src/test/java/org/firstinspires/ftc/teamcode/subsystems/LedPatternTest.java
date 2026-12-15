package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.LedOutputs;
import org.junit.Test;

/** PORT-MAP.md 6.7: the priority table (first match wins), the flash rates, and at most 4 changes a second. */
public class LedPatternTest {
    @Test
    public void thePriorityOrder() {
        LedPattern.In in = new LedPattern.In();
        assertSame(LedPattern.Light.READY, LedPattern.pick(in));
        in.positionUnknown = true;
        assertSame(LedPattern.Light.POSITION_UNKNOWN, LedPattern.pick(in));
        in.collecting = true;
        assertSame(LedPattern.Light.COLLECTING, LedPattern.pick(in));
        in.flower = true;
        assertSame(LedPattern.Light.FLOWER, LedPattern.pick(in));
        in.shotReady = true;
        assertSame(LedPattern.Light.SHOT_READY, LedPattern.pick(in));
        in.firing = true;
        assertSame(LedPattern.Light.FIRING, LedPattern.pick(in));
        in.turretZeroInvalid = true;
        assertSame(LedPattern.Light.TURRET_ZERO, LedPattern.pick(in));
        in.parkNow = true;
        assertSame(LedPattern.Light.PARK_NOW, LedPattern.pick(in));
        in.endgameCue = true;
        assertSame(LedPattern.Light.ENDGAME_CUE, LedPattern.pick(in));
        in.ehLost = true;
        assertSame(LedPattern.Light.EH_LOST, LedPattern.pick(in));
        in.loopError = true;
        assertSame(LedPattern.Light.LOOP_ERROR, LedPattern.pick(in));
        in.clear();
        assertSame(LedPattern.Light.READY, LedPattern.pick(in));
        in.parked = true;
        in.parkDriving = true;
        assertSame(LedPattern.Light.PARKED, LedPattern.pick(in));
    }

    @Test
    public void readyShowsTheAllianceColor() {
        LedPattern p = new LedPattern(null);
        assertEquals(LedPattern.RED, p.color(LedPattern.Light.READY, Alliance.RED), 0);
        assertEquals(LedPattern.BLUE, p.color(LedPattern.Light.READY, Alliance.BLUE), 0);
        assertEquals(LedPattern.AZURE, p.color(LedPattern.Light.PARKED, Alliance.RED), 0);
    }

    @Test
    public void fastFlashesAtTwoHertzAndSolidDoesNot() {
        LedPattern p = new LedPattern(null);
        double on = p.wanted(LedPattern.Light.PARK_NOW, Alliance.RED, 0.1);
        assertNotEquals(on, p.wanted(LedPattern.Light.PARK_NOW, Alliance.RED, 0.3), 0);
        assertEquals(on, p.wanted(LedPattern.Light.PARK_NOW, Alliance.RED, 0.6), 0);
        assertEquals(p.wanted(LedPattern.Light.PARKED, Alliance.RED, 0.1),
                p.wanted(LedPattern.Light.PARKED, Alliance.RED, 0.3), 0);
    }

    @Test
    public void atMostFourChangesInAnySecond() {
        Leds leds = new Leds(null);
        LedOutputs out = new LedOutputs();
        double[] changes = new double[400];
        int n = 0;
        double last = Double.NaN;
        // a condition that toggles every loop: the limiter must hold it
        for (int i = 0; i < 400; i++) {
            double t = i * 0.02;
            leds.in().clear();
            leds.in().collecting = (i & 1) == 0;
            leds.write(t, out);
            if (!Double.isNaN(last) && out.pos != last) {
                changes[n++] = t;
            }
            last = out.pos;
        }
        assertTrue(n > 4);
        for (int i = LedPattern.MAX_CHANGES_PER_S; i < n; i++) {
            assertTrue("five changes inside one second at " + changes[i],
                    changes[i] - changes[i - LedPattern.MAX_CHANGES_PER_S] >= 1.0 - 1e-9);
        }
        assertEquals(leds.pattern().shownLight().ordinal(), out.pattern);
    }
}
