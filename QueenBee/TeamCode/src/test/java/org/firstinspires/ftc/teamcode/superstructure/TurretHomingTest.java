package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretWrap;
import org.junit.Test;

/**
 * Rule 20: the turret homes against its hard stop only (no switch). A stall on the Through Bore zeros it at HOME_STOP_DEG and it
 * backs off inside the soft limit; no stall before the timeout, or an encoder that never moves, is a FAULT.
 */
public class TurretHomingTest {
    private static final double DT = 0.02;
    /** The encoder's unknown offset: raw = true angle + RAW_OFFSET. */
    private static final double RAW_OFFSET = 517.3;

    /** A turret between two stops (true angles), moving at {@code degPerSecPerPower} x power. No stops if {@code stops} false. */
    private static final class Sim {
        double angle;
        final double degPerSecPerPower;
        final boolean stops;
        final boolean encoderPlugged;

        Sim(double angle, double degPerSecPerPower, boolean stops, boolean encoderPlugged) {
            this.angle = angle;
            this.degPerSecPerPower = degPerSecPerPower;
            this.stops = stops;
            this.encoderPlugged = encoderPlugged;
        }

        void step(double power) {
            angle += power * degPerSecPerPower * DT;
            if (stops) {
                angle = Math.max(-Turret.HARD_LIMIT_DEG, Math.min(Turret.HARD_LIMIT_DEG, angle));
            }
        }

        double raw() {
            return encoderPlugged ? angle + RAW_OFFSET : RAW_OFFSET;
        }
    }

    /** Runs homing until it ends or {@code maxSec}; returns the time it ended. */
    private static double run(Sim sim, TurretHoming h, TurretZero z, double maxSec) {
        double t = 0.0;
        h.start(sim.raw(), t);
        while (t < maxSec) {
            t += DT;
            h.update(sim.raw(), t, z);
            if (!h.busy()) {
                return t;
            }
            sim.step(h.power());
        }
        return t;
    }

    private static void assertHomed(Sim sim, TurretHoming h, TurretZero z) {
        assertEquals(TurretHoming.State.DONE, h.state());
        assertTrue(z.homed());
        assertTrue(z.zeroedAtStop());
        // The zero is the stop: the reported angle equals the true angle.
        assertEquals(sim.angle, z.angle(sim.raw()), 0.5);
        // Backed off to the back-off angle, inside the soft limit.
        assertEquals(TurretHoming.backOffTargetDeg(), z.angle(sim.raw()), Turret.AIM_TOLERANCE_DEG + 0.5);
        assertTrue(Math.abs(z.angle(sim.raw())) < TurretWrap.softLimit());
        assertEquals(0.0, h.power(), 1e-9);
    }

    @Test
    public void stallZerosAtTheStopAndBacksOff() {
        Sim sim = new Sim(30.0, 200.0, true, true);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        run(sim, h, z, 30.0);
        assertHomed(sim, h, z);
        assertEquals(Turret.HOME_STOP_DEG + Turret.HOME_BACKOFF_DEG, TurretHoming.backOffTargetDeg(), 1e-9);
    }

    @Test
    public void startingOnTheNegativeStopHomesQuickly() {
        // AUTO start configuration: the turret rests on its negative stop. The probe proves the encoder, then it stalls again.
        Sim sim = new Sim(-Turret.HARD_LIMIT_DEG, 200.0, true, true);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        double t = run(sim, h, z, 30.0);
        assertHomed(sim, h, z);
        assertTrue("took " + t + " s", t < 2.5);
    }

    @Test
    public void startingOnThePositiveStopProbesTheOtherWay() {
        Sim sim = new Sim(Turret.HARD_LIMIT_DEG, 300.0, true, true);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        run(sim, h, z, 30.0);
        assertHomed(sim, h, z);
    }

    @Test
    public void noStallBeforeTheTimeoutIsAFault() {
        // The stop ring is missing: the turret never stalls.
        Sim sim = new Sim(0.0, 200.0, false, true);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        double t = run(sim, h, z, 60.0);
        assertEquals(TurretHoming.State.FAULT, h.state());
        assertTrue(h.faulted());
        assertTrue(h.faultReason().contains("timeout"));
        assertFalse(z.homed());
        assertEquals(0.0, h.power(), 1e-9);
        assertTrue(t > Turret.HOME_TIMEOUT_SEC);
        assertTrue(t < Turret.HOME_TIMEOUT_SEC + Turret.HOME_SPINUP_SEC + Turret.HOME_MOVE_MARGIN_SEC + 1.0);
    }

    @Test
    public void anEncoderThatNeverMovesIsAFault() {
        Sim sim = new Sim(0.0, 200.0, true, false);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        double t = run(sim, h, z, 30.0);
        assertEquals(TurretHoming.State.FAULT, h.state());
        assertTrue(h.faultReason().contains("did not move"));
        assertFalse(z.homed());
        assertEquals(0.0, h.power(), 1e-9);
        // Both probe directions, then the fault: well before the seek timeout.
        assertTrue(t <= 2 * (Turret.HOME_SPINUP_SEC + Turret.HOME_MOVE_MARGIN_SEC) + 2 * DT + 1e-9);
    }

    @Test
    public void aBackwardEncoderIsAFaultNotAZeroOnThePositiveStop() {
        // ENCODER_SIGN wrong: the Through Bore counts down while the servos drive the turret up.
        Sim sim = new Sim(0.0, 200.0, true, true);
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        double t = 0.0;
        h.start(RAW_OFFSET - sim.angle, t);
        while (t < 30.0 && h.busy()) {
            t += DT;
            h.update(RAW_OFFSET - sim.angle, t, z);
            sim.step(h.power());
        }
        assertEquals(TurretHoming.State.FAULT, h.state());
        assertTrue(h.faultReason().contains("ENCODER_SIGN"));
        assertFalse(z.homed());
        assertEquals(0.0, h.power(), 1e-9);
        // Caught in the probe, well before the turret could reach a stop.
        assertTrue(t < Turret.HOME_SPINUP_SEC + Turret.HOME_MOVE_MARGIN_SEC);
        assertTrue(Math.abs(sim.angle) < Turret.HARD_LIMIT_DEG);
    }

    @Test
    public void noStallIsDeclaredDuringTheSpinUpGrace() {
        TurretHoming h = new TurretHoming();
        TurretZero z = new TurretZero();
        double raw = 100.0;
        double t = 0.0;
        h.start(raw, t);
        // The probe moves the turret just past HOME_PROBE_DEG, then the turret sits still (as on a stop) from the seek's start.
        t += DT;
        raw += Turret.HOME_PROBE_DEG + 0.1;
        h.update(raw, t, z);
        assertEquals(TurretHoming.State.SEEK_STOP, h.state());
        double seekStart = t;
        while (t < seekStart + Turret.HOME_SPINUP_SEC - DT / 2) {
            t += DT;
            assertFalse(h.update(raw, t, z));
            assertEquals(TurretHoming.State.SEEK_STOP, h.state());
            assertFalse(z.homed());
            assertEquals(-Turret.HOME_POWER, h.power(), 1e-9);
        }
        // From the end of the grace, the stall must last HOME_STALL_SEC before the zero.
        boolean zeroed = false;
        double zeroedAt = Double.NaN;
        while (t < seekStart + Turret.HOME_SPINUP_SEC + Turret.HOME_STALL_SEC + 5 * DT && !zeroed) {
            t += DT;
            zeroed = h.update(raw, t, z);
            zeroedAt = t;
        }
        assertTrue(zeroed);
        assertTrue(zeroedAt >= seekStart + Turret.HOME_SPINUP_SEC + Turret.HOME_STALL_SEC - 1e-9);
        assertEquals(Turret.HOME_STOP_DEG, z.angle(raw), 1e-9);
        assertEquals(TurretHoming.State.BACK_OFF, h.state());
        assertTrue(h.power() > 0.0);  // backing off, away from the negative stop
    }

    @Test
    public void backOffTargetStaysInsideTheSoftLimit() {
        double b = Turret.HOME_BACKOFF_DEG;
        try {
            Turret.HOME_BACKOFF_DEG = 2.0;  // a tune that would leave the turret past the soft limit
            assertEquals(-TurretWrap.softLimit(), TurretHoming.backOffTargetDeg(), 1e-9);
        } finally {
            Turret.HOME_BACKOFF_DEG = b;
        }
    }

    @Test
    public void zeroHolderSources() {
        TurretZero z = new TurretZero();
        assertFalse(z.homed());
        assertEquals(TurretZero.Source.NONE, z.source());
        // Decision 16: the team sets the turret by hand on the left stop; INIT zeros there with no motion, and it is trusted.
        z.setByHandAtStop(40.0, Turret.HOME_STOP_DEG);
        assertTrue(z.homed());
        assertTrue(z.zeroedAtStop());
        assertEquals(TurretZero.Source.HAND_AT_STOP, z.source());
        assertEquals(Turret.HOME_STOP_DEG, z.angle(40.0), 1e-9);
        // The driver's fallback stall re-home replaces it.
        z.setZero(41.0, Turret.HOME_STOP_DEG);
        assertTrue(z.zeroedAtStop());
        assertEquals(TurretZero.Source.STALL_AT_STOP, z.source());
        double offset = z.offsetDeg();
        TurretZero carried = new TurretZero();
        carried.carry(offset);
        assertTrue(carried.zeroedAtStop());
        assertEquals(TurretZero.Source.CARRIED, carried.source());
        assertEquals(z.angle(100.0), carried.angle(100.0), 1e-9);
        carried.clear();
        assertFalse(carried.homed());
    }

    @Test
    public void handZeroIsOnTheLeftStopInsideTheSoftLimits() {
        // Decision 16: one stop (H's floating-shoe stop at -200 deg); soft limits stay at +/-190.
        assertEquals(-200.0, Turret.HOME_STOP_DEG, 1e-9);
        assertEquals(190.0, TurretWrap.softLimit(), 1e-9);
        assertTrue(Math.abs(Turret.HOME_STOP_DEG) > TurretWrap.softLimit());
        // The checklist names a direction and the marked stop, not "left" (left of what?).
        String check = Turret.PREMATCH_CHECK.toLowerCase(java.util.Locale.US);
        assertTrue(check.contains("clockwise") && check.contains("zero stop"));
    }

    @Test
    public void stallWatchTripsOnlyWhenPushingWithoutMoving() {
        TurretStallWatch w = new TurretStallWatch();
        double t = 0.0;
        // Moving fast with power: no trip.
        for (int i = 0; i < 50; i++) {
            t += 0.02;
            assertFalse(w.update(i * 2.0, 0.6, t));
        }
        // Low power and still (holding on target): no trip.
        for (int i = 0; i < 50; i++) {
            t += 0.02;
            assertFalse(w.update(98.0, 0.1, t));
        }
        // Pushing hard and not moving (a jam, or a stop inside the soft limits: a bad hand zero): trips after STALL_WATCH_SEC.
        double start = t;
        boolean tripped = false;
        while (t - start < Turret.STALL_WATCH_SEC + 0.2) {
            t += 0.02;
            tripped = w.update(98.0, 0.5, t);
        }
        assertTrue(tripped);
        assertEquals(98.0, w.trippedAtDeg(), 1e-9);
        // Latched until reset.
        t += 0.02;
        assertTrue(w.update(120.0, 0.0, t));
        w.reset();
        assertFalse(w.tripped());
    }

    @Test
    public void stallWatchIgnoresEncoderJitterOnAStalledStop() {
        // Stalled on a preloaded TPU stop: the encoder flickers one count (0.016 deg) per 8 ms loop, which is 2 deg/s as a
        // per-loop speed. Measured as travel over the window, it still trips.
        TurretStallWatch w = new TurretStallWatch();
        double count = 360.0 / Turret.COUNTS_PER_REV;
        double t = 0.0;
        boolean tripped = false;
        for (int i = 0; i < 100 && !tripped; i++) {
            t += 0.008;
            tripped = w.update(42.0 + (i % 2) * count, 0.6, t);
        }
        assertTrue(tripped);
        assertTrue(t >= Turret.STALL_WATCH_SEC - 1e-9);
    }

    @Test
    public void stallWatchTripsAtTheStartingAngleOnTheWrongStop() {
        // Hand zero taken on the wrong stop: the code thinks -200, the first command drives positive, nothing moves.
        TurretStallWatch w = new TurretStallWatch();
        double t = 0.0;
        boolean tripped = false;
        while (t < 1.0 && !tripped) {
            t += 0.02;
            tripped = w.update(Turret.HOME_STOP_DEG, 0.8, t);
        }
        assertTrue(tripped);
        assertEquals(Turret.HOME_STOP_DEG, w.trippedAtDeg(), 1e-9);
        // A slow but real move (more than STALL_WATCH_MIN_MOVE_DEG per window) is not a stall.
        TurretStallWatch slow = new TurretStallWatch();
        t = 0.0;
        for (int i = 0; i < 100; i++) {
            t += 0.02;
            assertFalse(slow.update(i * 0.06, 0.4, t));  // 3 deg/s
        }
    }

    @Test
    public void theSpeedTaperSlowsTheTurretNearALimit() {
        double l = TurretWrap.softLimit();
        // Far from the limits: untouched.
        assertEquals(1.0, TurretController.taper(1.0, 0.0, 300.0), 1e-12);
        // Within the zone, toward the limit: capped.
        assertEquals(Turret.TAPER_MAX_POWER, TurretController.taper(1.0, l - 10.0, 20.0), 1e-12);
        assertEquals(-Turret.TAPER_MAX_POWER, TurretController.taper(-1.0, -l + 10.0, -20.0), 1e-12);
        // Already turning toward the limit faster than the taper speed: cut for this loop.
        assertEquals(0.0, TurretController.taper(1.0, l - 10.0, Turret.TAPER_MAX_DEG_PER_SEC + 50.0), 1e-12);
        // Away from the limit (leaving the stop at the start): untouched.
        assertEquals(1.0, TurretController.taper(1.0, Turret.HOME_STOP_DEG, 0.0), 1e-12);
        // The closed loop applies it.
        TurretController c = new TurretController();
        assertTrue(Math.abs(c.power(l, l - 20.0, 0.0)) <= Turret.TAPER_MAX_POWER + 1e-12);
    }
}
