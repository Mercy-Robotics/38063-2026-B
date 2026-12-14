package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;
import org.junit.Before;
import org.junit.Test;

/**
 * M1-PLAN.md section 4 {@code TurretIOHardwareTest}; M0-NOTES.md N30: the Through Bore is read through frontLeft's
 * encoder port, so frontLeft's motor direction is undone before the turret's own sign; flipping {@code FRONT_LEFT}
 * never flips the turret. Two CR servo writes per change (A4 default).
 */
public class TurretIOHardwareTest {
    private TxCounter tx;
    private OutputCache cache;
    private Faults faults;
    private SlowWriteQueue slow;
    private Fakes.CrServo a;
    private Fakes.CrServo b;
    private Fakes.Motor fl;
    private HardwareLoop loop;

    @Before
    public void setUp() {
        tx = new TxCounter();
        cache = new OutputCache(tx, 8);
        faults = new Faults();
        slow = new SlowWriteQueue(tx, (k, d, x, v) -> { });
        a = new Fakes.CrServo();
        b = new Fakes.CrServo();
        fl = new Fakes.Motor();
        loop = new HardwareLoop(new Fakes.FakeClock());
    }

    private TurretIOHardware turret(boolean frontLeftReversed, boolean encoderReversed) {
        CachedMotor m = new CachedMotor(fl, "frontLeft", OutputCache.HUB_CH, frontLeftReversed, true, Double.NaN,
                cache, faults, slow);
        CachedCrServo sa = new CachedCrServo(a, "turretA", OutputCache.HUB_CH, false, cache, faults, slow);
        CachedCrServo sb = new CachedCrServo(b, "turretB", OutputCache.HUB_CH, false, cache, faults, slow);
        return new TurretIOHardware(sa, sb, m, encoderReversed, loop);
    }

    private TurretInputs read(TurretIOHardware t) {
        TurretInputs in = new TurretInputs();
        t.updateInputs(in);
        return in;
    }

    @Test
    public void flippingFrontLeftKeepsTheTurretSign() {
        fl.position = 1234; // the raw count on the encoder port
        fl.velocity = 50;
        TurretInputs forward = read(turret(false, false));
        TurretInputs reversed = read(turret(true, false));
        assertEquals(1234, forward.rawCounts);
        assertEquals(1234, reversed.rawCounts);
        assertEquals(50, forward.rawCountsPerS, 0.0);
        assertEquals(50, reversed.rawCountsPerS, 0.0);
    }

    @Test
    public void theTurretEncoderDirectionAppliesAfterTheUndo() {
        fl.position = 1234;
        assertEquals(-1234, read(turret(true, true)).rawCounts);
        assertEquals(-1234, read(turret(false, true)).rawCounts);
    }

    @Test
    public void aDirectionChangeAfterBuildIsStillUndone() {
        fl.position = 77;
        TurretIOHardware t = turret(false, false);
        fl.reversed = true; // Pedro or a config edit flips frontLeft later
        assertEquals(77, read(t).rawCounts);
    }

    @Test
    public void bothServosGetTheSamePowerAsTwoWrites() {
        TurretIOHardware t = turret(true, false);
        TurretOutputs out = new TurretOutputs();
        out.power = 0.4;
        tx.beginLoop();
        cache.beginLoop(1);
        t.applyOutputs(out);
        assertEquals(1, a.powers.size());
        assertEquals(1, b.powers.size());
        assertEquals(0.4, b.powers.get(0), 0.0);
        assertEquals(2, tx.txOf(TxKind.WRITE));
    }

    @Test
    public void noEncoderReadWhileTheChBulkDataIsBad() {
        fl.position = 5;
        TurretIOHardware t = turret(false, false);
        loop.chOk = false;
        assertFalse(read(t).connected);
    }

    @Test
    public void aThrownReadIsCaught() {
        TurretIOHardware t = turret(false, false);
        fl.throwOnRead = true;
        assertFalse(read(t).connected);
    }
}
