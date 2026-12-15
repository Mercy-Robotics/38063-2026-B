package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.junit.Test;

/** PORT-MAP.md 6.1: field- and robot-centric, the turn halved while collecting, skew compensation, the speed scale. */
public class TeleOpDriveMixerTest {
    private static final double EPS = 1e-9;

    @Test
    public void robotCentricIgnoresTheHeading() {
        TeleOpDriveMixer m = new TeleOpDriveMixer(new TuningShadow());
        m.mix(1.0, 0, 0, false, false, Math.PI / 2, 0.0, 1.0);
        assertEquals(1.0, m.forward(), EPS);
        assertEquals(0.0, m.left(), EPS);
    }

    @Test
    public void fieldCentricRotatesByMinusTheHeading() {
        TeleOpDriveMixer m = new TeleOpDriveMixer(null);
        // the robot faces field +y (90 deg); a push away from the driver (field +x) is robot-right
        m.mix(1.0, 0, 0, false, true, Math.PI / 2, 0.0, 1.0);
        assertEquals(0.0, m.forward(), EPS);
        assertEquals(-1.0, m.left(), EPS);
        // NaN heading falls back to robot-centric
        m.mix(1.0, 0, 0, false, true, Double.NaN, 0.0, 1.0);
        assertEquals(1.0, m.forward(), EPS);
    }

    @Test
    public void skewCompensationRotatesByTheTurnRateTimesTau() {
        TeleOpDriveMixer m = new TeleOpDriveMixer(null);
        double rate = 3.0;
        m.mix(1.0, 0, 0, false, true, 0.0, rate, 1.0);
        double a = -rate * TeleOpDriveMixer.SKEW_TAU_S;
        assertEquals(Math.cos(a), m.forward(), EPS);
        assertEquals(Math.sin(a), m.left(), EPS);
        // robot-centric: no compensation
        m.mix(1.0, 0, 0, false, false, 0.0, rate, 1.0);
        assertEquals(1.0, m.forward(), EPS);
    }

    @Test
    public void turnHalvedWhileCollecting() {
        TeleOpDriveMixer m = new TeleOpDriveMixer(null);
        m.mix(0, 0, 1.0, true, false, 0.0, 0.0, 1.0);
        assertEquals(0.9 * TeleOpDriveMixer.COLLECT_TURN_SCALE, m.turn(), EPS);
    }

    @Test
    public void slowModeScalesTranslationAndTurn() {
        TeleOpDriveMixer m = new TeleOpDriveMixer(null);
        m.mix(1.0, 0, 1.0, false, false, 0.0, 0.0, 0.4);
        assertEquals(0.4, m.forward(), EPS);
        assertEquals(0.36, m.turn(), EPS);
        m.mix(1.0, 0, 1.0, false, false, 0.0, 0.0, Double.NaN);
        assertEquals(0.0, m.forward(), EPS);
    }
}
