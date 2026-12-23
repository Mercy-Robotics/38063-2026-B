package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Test;

/**
 * ShovelV2ValuesTest (M5-PLAN.md 1.1 SUPER row): every shovel number comes from QbTuning.Shovel (SHOVEL-SPEC-v2,
 * PROVISIONAL [VERIFY SHOVEL-v2]); the machine's and the subsystem's start values equal QbTuning's, the view fills
 * them from their own slots, and the spec's geometry holds (servo degrees from STOW = (STOW_ALPHA - alpha) / 1.1).
 */
public class ShovelV2ValuesTest {
    private static final double E = 1e-12;

    @Test
    public void theViewFillsEveryValueFromItsSlot() {
        TuningShadow v = new TuningShadow();
        Shovel s = new Shovel();
        ShovelMachine m = new ShovelMachine(s);
        m.bind(v);
        m.fill(v);
        assertEquals(Math.toRadians(QbTuning.Shovel.GATE_ALPHA_DEG), m.gateAlphaRad, 1e-9);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_DEG), m.drainRad, 1e-9);
        assertEquals(QbTuning.Shovel.STOW_SERVO_POS, s.stowServoPos, 1e-9);
        assertEquals(QbTuning.Shovel.FB_V_AT_STOW, s.fbVAtStow, 1e-9);
    }

    @Test
    public void theSpecGeometryHolds() {
        Shovel s = new Shovel();
        assertEquals(0.0, s.servoDegFor(s.stowAlphaDeg), E);
        assertEquals((s.stowAlphaDeg - 29.0) / s.shaftPerServo, s.servoDegFor(29.0), E);
        assertEquals(29.0, s.alphaFor(s.servoDegFor(29.0)), 1e-9);
        assertEquals(s.stowServoPos, s.positionFor(0.0), E);
        assertTrue("INSERT is reachable inside the servo's travel", s.positionFor(s.insertServoDeg()) > 0.0
                && s.positionFor(s.insertServoDeg()) < 1.0);
    }

    @Test
    public void theDrainSetpointsAreOrdered() {
        ShovelMachine m = new ShovelMachine(new Shovel());
        assertTrue(m.drainLowRad <= m.drainRad && m.drainRad <= m.drainHighRad);
        assertTrue(m.drainHighRad <= m.drainCapRad && m.drainCapRad <= ShovelMachine.STAGE_MAX_RAD);
        assertTrue(m.ridingDrainHighRad <= m.ridingDrainCapRad);
        assertTrue("GATE sits between INSERT and STOW", m.insertAlphaRad < m.gateAlphaRad
                && m.gateAlphaRad < m.stowAlphaRad);
    }
}
