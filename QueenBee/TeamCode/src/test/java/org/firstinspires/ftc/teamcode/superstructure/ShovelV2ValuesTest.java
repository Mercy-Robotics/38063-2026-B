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
    public void theMachinesStartValuesAreQbTunings() {
        ShovelMachine m = new ShovelMachine(new Shovel());
        assertEquals(Math.toRadians(QbTuning.Shovel.STOW_ALPHA_DEG), m.stowAlphaRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.GATE_ALPHA_DEG), m.gateAlphaRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.INSERT_ALPHA_DEG), m.insertAlphaRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_LOW_DEG), m.drainLowRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_DEG), m.drainRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_HIGH_DEG), m.drainHighRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_CAP_DEG), m.drainCapRad, E);
        assertEquals(QbTuning.Shovel.RIDING_BRACKET_SET, m.ridingSet);
        assertEquals(Math.toRadians(QbTuning.Shovel.RIDING_DRAIN_DEG), m.ridingDrainRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.RIDING_DRAIN_HIGH_DEG), m.ridingDrainHighRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.RIDING_DRAIN_CAP_DEG), m.ridingDrainCapRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_STAGE_STEP_DEG), m.stageStepRad, E);
        assertEquals(QbTuning.Shovel.DRAIN_STAGE_WAIT_S, m.stageWaitS, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DRAIN_STAGE_MAX_DEG), ShovelMachine.STAGE_MAX_RAD, E);
        assertEquals(QbTuning.Shovel.SEAT_STILL_S, m.seatStillS, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.SEAT_STILL_BAND_DEG), m.seatStillBandRad, E);
        assertEquals(QbTuning.Shovel.SEAT_TIMEOUT_S, m.seatTimeoutS, E);
        assertEquals(QbTuning.Shovel.DOCK_LATERAL_TOL_M, m.dockLateralTolM, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.DOCK_YAW_TOL_DEG), m.dockYawTolRad, E);
        assertEquals(QbTuning.Shovel.DEPLOY_STANDOFF_M, m.deployStandoffM, E);
        assertEquals(QbTuning.Shovel.FRONT_SENSOR_TOL_M, m.frontSensorTolM, E);
        assertEquals(QbTuning.Shovel.MOVE_TIMEOUT_S, m.moveTimeoutS, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.ARRIVE_BAND_DEG), m.arriveBandRad, E);
        assertEquals(Math.toRadians(QbTuning.Shovel.FB_FAULT_BAND_DEG), m.fbFaultBandRad, E);
        assertEquals(QbTuning.Shovel.PULL_BENCH_PASSED, m.benchPassed);
    }

    @Test
    public void theSubsystemsStartValuesAreQbTunings() {
        Shovel s = new Shovel();
        assertEquals(QbTuning.Shovel.STOW_ALPHA_DEG, s.stowAlphaDeg, E);
        assertEquals(QbTuning.Shovel.INSERT_ALPHA_DEG, s.insertAlphaDeg, E);
        assertEquals(QbTuning.Shovel.SHAFT_PER_SERVO, s.shaftPerServo, E);
        assertEquals(QbTuning.Shovel.SERVO_DEG_PER_UNIT, s.servoDegPerUnit, E);
        assertEquals(QbTuning.Shovel.STOW_SERVO_POS, s.stowServoPos, E);
        assertEquals((double) Integer.signum(QbTuning.Shovel.SERVO_SIGN), s.servoSign, E);
    }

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
