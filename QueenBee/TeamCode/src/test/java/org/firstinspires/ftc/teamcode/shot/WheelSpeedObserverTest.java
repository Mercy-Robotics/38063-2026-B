package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 5.4: the 2-state filter on synthetic 42-count positions (with read-time jitter)
 * settles inside the at-speed band; the hub velocity register sharpens it; it tracks a ball's load step;
 * {@code predictAtRelease} matches the plant over tau; an input older than one loop is refused (fails closed).
 */
public class WheelSpeedObserverTest {
    private static final double LOOP_S = 0.02;

    /** The same flywheel model as the observer, integrated finely; positions in exact radians. */
    private static final class Plant {
        final ShotParams p = ShotFixtures.params();
        final double j = QbConfig.Shooter.INERTIA_MAIN_KG_M2;
        final double n = 1.0 / QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
        final double kt = n * p.motorStallNm / 12.0;
        final double a = kt * (12.0 / QbConfig.Shooter.MOTOR_FREE_RAD_PER_S) * n / j;
        double omega;
        double angle;
        double load;

        void run(double volts, double dt) {
            int k = 200;
            double h = dt / k;
            for (int i = 0; i < k; i++) {
                double drag = omega > 0 ? p.flywheelDragNm : 0;
                double acc = (kt * volts - j * a * omega - drag - load) / j;
                omega += acc * h;
                angle += omega * h;
            }
        }

        long counts() {
            return (long) Math.floor(angle / (2 * Math.PI / 42.0));
        }
    }

    @Test
    public void positionOnlySettlesInsideTheBand() {
        Plant plant = new Plant();
        WheelSpeedObserver obs = new WheelSpeedObserver(ShotFixtures.params());
        Random rnd = new Random(7);
        double t = 0;
        double volts = 9.0;
        for (int i = 0; i < 150; i++) {
            double dt = LOOP_S + 0.001 * rnd.nextGaussian();
            plant.run(volts, dt);
            t += dt;
            assertTrue(obs.update(volts, plant.counts(), dt, t));
        }
        double band = ShotFixtures.params().wheelAtSpeedRel;
        assertEquals("speed", plant.omega, obs.radPerS(), band * plant.omega);
        // position alone stays noisy (5.4: the read-time jitter is position noise); the register is what sharpens it
        assertTrue("varRel " + obs.varRel(), obs.varRel() > 0 && Double.isFinite(obs.varRel()));
        positionOnlyVarRel = obs.varRel();
    }

    private static double positionOnlyVarRel = Double.NaN;

    @Test
    public void hubVelocityRegisterSharpensAndTracksALoadStep() {
        Plant plant = new Plant();
        WheelSpeedObserver obs = new WheelSpeedObserver(ShotFixtures.params());
        Random rnd = new Random(8);
        double t = 0;
        double volts = 10.0;
        double worstAfter = 0;
        for (int i = 0; i < 200; i++) {
            if (i == 120) {
                plant.load = 0.05; // a ball in the pinch for a few loops
            }
            if (i == 124) {
                plant.load = 0.0;
            }
            plant.run(volts, LOOP_S);
            t += LOOP_S;
            double cps = plant.omega / (2 * Math.PI / 42.0) + 20.0 * rnd.nextGaussian();
            assertTrue(obs.update(volts, plant.counts(), cps, LOOP_S, t));
            if (i > 60) {
                worstAfter = Math.max(worstAfter, Math.abs(obs.radPerS() - plant.omega) / plant.omega);
            }
        }
        double band = ShotFixtures.params().wheelAtSpeedRel;
        assertTrue("worst relative error " + worstAfter, worstAfter < band);
        assertTrue("varRel with the register " + obs.varRel(), obs.varRel() > 0 && obs.varRel() < band * band);
        if (positionOnlyVarRel == positionOnlyVarRel) {
            assertTrue(obs.varRel() < positionOnlyVarRel);
        }
    }

    @Test
    public void predictAtReleaseMatchesThePlant() {
        Plant plant = new Plant();
        WheelSpeedObserver obs = new WheelSpeedObserver(ShotFixtures.params());
        double t = 0;
        for (int i = 0; i < 100; i++) {
            plant.run(8.0, LOOP_S);
            t += LOOP_S;
            obs.update(8.0, plant.counts(), plant.omega / (2 * Math.PI / 42.0), LOOP_S, t);
        }
        // the volts step up; 0.12 s later the plant is faster
        double predicted = obs.predictAtRelease(11.0, 0.12);
        double start = obs.radPerS();
        plant.run(11.0, 0.12);
        assertTrue(predicted > start);
        assertEquals(plant.omega, predicted, 0.005 * plant.omega);
        assertEquals(start, obs.predictAtRelease(11.0, 0.0), 0.0);
        // the model's time constant is about 0.6 s (SHOT-PHYSICS.md 5.8: 0.62 to 0.64 s)
        assertEquals(0.6, 1.0 / obs.decayRatePerS(), 0.06);
    }

    @Test
    public void staleOrBadInputFailsClosed() {
        WheelSpeedObserver obs = new WheelSpeedObserver(ShotFixtures.params());
        assertFalse(obs.fresh(0.0, LOOP_S));
        assertEquals(Double.POSITIVE_INFINITY, obs.inputAgeS(0.0), 0.0);
        assertTrue(obs.update(9.0, 0, LOOP_S, 0.00));
        assertTrue(obs.update(9.0, 5, LOOP_S, 0.02));
        assertTrue(obs.fresh(0.03, LOOP_S));
        // an input older than one loop is refused
        assertFalse(obs.fresh(0.02 + 1.5 * LOOP_S, LOOP_S));
        double before = obs.radPerS();
        assertFalse(obs.update(Double.NaN, 9, LOOP_S, 0.04));
        assertFalse(obs.update(9.0, 9, Double.POSITIVE_INFINITY, 0.04));
        assertFalse(obs.update(9.0, 9, 0.0, 0.04));
        assertFalse(obs.update(9.0, 9, -0.01, 0.04));
        assertEquals(before, obs.radPerS(), 0.0);
        assertEquals(0.02, obs.inputAgeS(0.04), 1e-12);
        obs.reset(100.0);
        assertEquals(100.0, obs.radPerS(), 0.0);
        assertFalse(obs.fresh(0.04, LOOP_S));
    }
}
