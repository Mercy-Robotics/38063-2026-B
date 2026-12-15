package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Before;
import org.junit.Test;

/**
 * TurretRehome (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.3, decision A5): after START only, while safe (the shovel
 * STOW or GATE [VERIFY SHOVEL-v2], the lift in its sweep band, no shot, not G403, not after the end); a slow powered
 * move to the -200 deg stop, the stop recognized by encoder speed, re-zero, back off to -185 deg, verify; one SUSPECT
 * retry; FAULT after the tries. Moves the TurretHomingTest cases that still apply. Runs on a small turret model.
 */
public class TurretRehomeTest {
    private static final double CPR = QbConfig.Turret.COUNTS_PER_RAD;
    private static final double STOP = QbConfig.Turret.ZERO_STOP_RAD;
    private static final double DT = 0.02;
    /** Model: rad/s per unit power. */
    private static final double K = 15.0;
    private static final long OFFSET = 12345;

    private TurretRehome r;
    private TurretZero z;
    private TurretRehome.In in;
    private double theta;
    private double t;
    private boolean encoderDead;
    private long deadRaw;

    @Before
    public void setUp() {
        r = new TurretRehome();
        z = new TurretZero();
        in = new TurretRehome.In();
        in.started = true;
        in.shovelSafe = true;
        in.liftInSweepBand = true;
        in.rawValid = true;
        in.dtS = DT;
        theta = 0.0;
        t = 0.0;
    }

    private long raw() {
        return encoderDead ? deadRaw : Math.round(theta * CPR) + OFFSET;
    }

    /** One loop: the rehome reads the model, the model moves by the rehome's power. */
    private void step() {
        t += DT;
        in.tS = t;
        in.raw = raw();
        in.zeroValid = z.valid();
        in.angleRad = z.angleRad(in.raw);
        r.update(in);
        if (r.setNow()) {
            z.setFromRehome(r.setRaw());
        }
        double before = theta;
        theta = Math.max(STOP, Math.min(-STOP, theta + r.power() * K * DT));
        in.countsPerS = encoderDead ? 0.0 : (theta - before) / DT * CPR;
    }

    private void runUntil(SuperState.Rehome s, double maxS) {
        double end = t + maxS;
        while (r.state() != s && t < end) {
            step();
        }
    }

    @Test
    public void neverInInit() {
        in.started = false;
        for (int k = 0; k < 50; k++) {
            step();
            assertEquals(SuperState.Rehome.IDLE, r.state());
            assertEquals(0.0, r.power(), 0.0);
        }
    }

    @Test
    public void aLostZeroIsFoundOnTheNegativeStopAndBacksOffToMinus185() {
        theta = 1.0;
        runUntil(SuperState.Rehome.VERIFY, 60.0);
        assertEquals(SuperState.Rehome.VERIFY, r.state());
        assertTrue(z.valid());
        assertEquals(TurretZero.Source.REHOMED, z.source());
        assertEquals("the zero matches the true angle", theta, z.angleRad(raw()), Math.toRadians(1.0));
        assertTrue("backed off to -185 deg", theta >= r.backoffTargetRad - Math.toRadians(1.0));
        assertTrue(theta <= r.backoffTargetRad + Math.toRadians(5.0));
        runUntil(SuperState.Rehome.IDLE, r.verifyWindowS + 1.0);
        assertEquals(SuperState.Rehome.IDLE, r.state());
        assertEquals(0, r.tries());
    }

    @Test
    public void startingOnTheNegativeStopHomesQuickly() {
        theta = STOP;
        runUntil(SuperState.Rehome.SET, 5.0);
        assertEquals(SuperState.Rehome.SET, r.state());
        assertTrue("found inside a second", t < 1.0);
        assertTrue(z.valid());
        assertEquals(STOP, z.angleRad(raw()), Math.toRadians(1.0));
        step();
        assertEquals(theta, z.angleRad(raw()), Math.toRadians(1.0));
    }

    @Test
    public void thePowerNeverPassesTheCap() {
        theta = 2.0;
        for (int k = 0; k < 2000 && r.state() != SuperState.Rehome.IDLE; k++) {
            step();
            assertTrue(Math.abs(r.power()) <= r.powerMax + 1e-12);
            if (r.state() == SuperState.Rehome.SEEK) {
                assertTrue("toward the negative stop only", r.power() <= 0.0);
            }
        }
    }

    @Test
    public void itWaitsWhileNotSafe() {
        in.shotPending = true;
        for (int k = 0; k < 50; k++) {
            step();
        }
        assertEquals(SuperState.Rehome.WAIT_SAFE, r.state());
        in.shotPending = false;
        in.shovelSafe = false;
        step();
        assertEquals("the shovel out of STOW and GATE blocks it", SuperState.Rehome.WAIT_SAFE, r.state());
        in.shovelSafe = true;
        in.g403 = true;
        step();
        assertEquals(SuperState.Rehome.WAIT_SAFE, r.state());
        in.g403 = false;
        step();
        assertEquals(SuperState.Rehome.SEEK, r.state());
        assertTrue(r.ownsTurret());
    }

    @Test
    public void becomingUnsafeMidMoveAborts() {
        theta = 1.0;
        step();
        step();
        assertEquals(SuperState.Rehome.SEEK, r.state());
        in.liftInSweepBand = false;
        step();
        assertEquals(SuperState.Rehome.WAIT_SAFE, r.state());
        assertEquals(TurretRehome.Event.ABORTED, r.event());
        assertEquals(0.0, r.power(), 0.0);
        assertFalse(r.ownsTurret());
    }

    @Test
    public void aWrongEstimateIsSuspectAndRetriedSlowly() {
        theta = 1.0;
        in.estAngleRad = 1.0 + 3.0 * r.predictWindowRad;
        boolean suspect = false;
        double end = t + 60.0;
        while (r.state() != SuperState.Rehome.VERIFY && t < end) {
            step();
            suspect |= r.event() == TurretRehome.Event.SUSPECT;
            if (r.state() == SuperState.Rehome.SEEK) {
                in.estAngleRad = Double.NaN;
            }
        }
        assertTrue(suspect);
        assertEquals(SuperState.Rehome.VERIFY, r.state());
        assertEquals(theta, z.angleRad(raw()), Math.toRadians(1.0));
    }

    @Test
    public void aDeadEncoderFaultsAfterTheTries() {
        theta = 1.0;
        encoderDead = true;
        deadRaw = 777;
        double end = t + 10.0 * r.maxTries * 60.0;
        while (!r.faulted() && t < end) {
            step();
            if (r.state() == SuperState.Rehome.WAIT_SAFE && z.valid()) {
                z.invalidate();
            }
        }
        assertTrue(r.faulted());
        assertEquals(r.maxTries, r.tries());
        for (int k = 0; k < 20; k++) {
            step();
            assertEquals("FAULT is final", SuperState.Rehome.FAULT, r.state());
            assertEquals(0.0, r.power(), 0.0);
        }
    }

    @Test
    public void everyTryHasATimeout() {
        theta = 1.0;
        step();
        step();
        assertTrue(r.tryTimeoutS() > 0.0);
        assertTrue(r.tryTimeoutS() < 60.0);
    }

    @Test
    public void aTagMismatchAtVerifyFailsTheTry() {
        theta = 1.0;
        runUntil(SuperState.Rehome.VERIFY, 60.0);
        in.tagResidualRad = 2.0 * r.tagResidualRad;
        step();
        assertEquals(1, r.tries());
        assertEquals(SuperState.Rehome.WAIT_SAFE, r.state());
    }

    @Test
    public void aChannelResetAbortsTheMove() {
        theta = 1.0;
        step();
        step();
        r.chReset(t);
        assertEquals(SuperState.Rehome.WAIT_SAFE, r.state());
        assertEquals(TurretRehome.Event.ABORTED, r.event());
    }
}
