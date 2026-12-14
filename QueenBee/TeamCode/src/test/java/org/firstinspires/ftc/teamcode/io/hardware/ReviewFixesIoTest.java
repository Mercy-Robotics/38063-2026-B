package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Test;

/**
 * The hardware-IO fixes of the M1 reviews (docs/m1/review-spec.md, review-rules.md): the Limelight pipeline switch is a
 * blocking call that runs only in INIT, paced and capped (R1); a failed match read keeps the last phase (R17); the IMU
 * read counts its two transactions and refuses a blocking re-initialization while RUNNING (finding 8, R7); a NaN power
 * on a motor or CR servo is sent as an exact 0 (finding 9).
 */
public class ReviewFixesIoTest {
    private final Fakes.FakeClock clock = new Fakes.FakeClock();
    private final HardwareLoop loop = new HardwareLoop(clock);
    private final Faults faults = new Faults();

    private void tick(double dtS) {
        loop.loopIndex++;
        loop.tS += dtS;
    }

    @Test
    public void theDefaultPipelineIsNoSwitch() {
        Fakes.Limelight dev = new Fakes.Limelight();
        LimelightIOHardware ll = new LimelightIOHardware(dev, loop, faults);
        LimelightOutputs out = new LimelightOutputs();
        for (int i = 0; i < 100; i++) {
            tick(0.02);
            ll.applyOutputs(out);
        }
        assertEquals("pipeline -1 asks for nothing", 0, dev.switches);
    }

    @Test
    public void aFailingSwitchIsPacedAndCappedInInit() {
        Fakes.Limelight dev = new Fakes.Limelight();
        dev.switchAnswer = false;
        LimelightIOHardware ll = new LimelightIOHardware(dev, loop, faults);
        LimelightOutputs out = new LimelightOutputs();
        out.pipeline = 1;
        for (int i = 0; i < 1000; i++) {                 // 20 s of INIT at 50 Hz
            tick(0.02);
            ll.applyOutputs(out);
        }
        assertEquals("capped", LimelightIOHardware.SWITCH_MAX_TRIES, dev.switches);
        assertEquals(LimelightIOHardware.SWITCH_MAX_TRIES, ll.switchCalls());
    }

    @Test
    public void aBlockingSwitchIsTriedOncePerPeriodAndNeverWhileRunning() {
        Fakes.Limelight dev = new Fakes.Limelight();
        dev.switchAnswer = false;
        dev.switchBlockMs = 5;
        LimelightIOHardware ll = new LimelightIOHardware(dev, loop, faults);
        LimelightOutputs out = new LimelightOutputs();
        out.pipeline = 2;
        loop.phase = MatchInputs.Phase.RUNNING;
        for (int i = 0; i < 200; i++) {
            tick(0.02);
            ll.applyOutputs(out);
        }
        assertEquals("never while RUNNING", 0, dev.switches);
        loop.phase = MatchInputs.Phase.INIT;
        for (int i = 0; i < 25; i++) {                   // 0.5 s: under one period
            tick(0.02);
            ll.applyOutputs(out);
        }
        assertEquals("one try per period", 1, dev.switches);
        dev.switchAnswer = true;
        for (int i = 0; i < 100; i++) {
            tick(0.02);
            ll.applyOutputs(out);
        }
        assertEquals("a success ends the tries", 2, dev.switches);
    }

    @Test
    public void aFailedMatchReadKeepsTheLastPhase() {
        final boolean[] fail = {false};
        MatchSource src = new MatchSource() {
            @Override
            public MatchInputs.Phase phase() {
                if (fail[0]) {
                    throw new IllegalStateException("read");
                }
                return MatchInputs.Phase.RUNNING;
            }

            @Override
            public boolean started() {
                return true;
            }

            @Override
            public boolean stopRequested() {
                return false;
            }

            @Override
            public MatchInputs.Kind kind() {
                return MatchInputs.Kind.TELEOP;
            }

            @Override
            public Alliance alliance() {
                return Alliance.BLUE;
            }
        };
        MatchIOHardware m = new MatchIOHardware(src, loop);
        MatchInputs in = new MatchInputs();
        m.updateInputs(in);
        assertEquals(MatchInputs.Phase.RUNNING, in.phase);
        assertEquals("the alliance is a logged input", Alliance.BLUE, in.alliance);
        fail[0] = true;
        m.updateInputs(in);
        assertEquals("not INIT in the middle of a match", MatchInputs.Phase.RUNNING, in.phase);
        assertEquals(MatchInputs.Phase.RUNNING, loop.phase);
        assertEquals(1, m.readFaults());
    }

    @Test
    public void anImuReadCountsTwoTransactionsAndReinitIsRefusedWhileRunning() {
        TxCounter tx = new TxCounter();
        Fakes.Imu dev = new Fakes.Imu();
        ImuIOHardware[] holder = new ImuIOHardware[1];
        SlowWriteQueue slow = new SlowWriteQueue(tx, (k, d, a, v) -> holder[0].slowWrite(k, a, v));
        ImuIOHardware imu = new ImuIOHardware(dev, loop, tx, faults, slow);
        holder[0] = imu;
        tx.beginLoop();
        loop.schedule.imu = true;
        imu.updateInputs(new ImuInputs());
        assertEquals("the quaternion and the rate", 2, tx.txOf(TxKind.I2C_READ));

        ImuOutputs out = new ImuOutputs();
        loop.phase = MatchInputs.Phase.RUNNING;
        out.requestReinit = true;
        imu.applyOutputs(out);
        assertEquals(0, slow.pending());
        assertEquals(1, imu.reinitRefusals());
        out.requestReinit = false;
        imu.applyOutputs(out);
        loop.phase = MatchInputs.Phase.INIT;
        out.requestReinit = true;
        imu.applyOutputs(out);
        assertEquals("allowed in INIT", 1, slow.pending());
    }

    @Test
    public void aNanPowerIsSentAsAnExactZero() {
        TxCounter tx = new TxCounter();
        OutputCache cache = new OutputCache(tx, 8);
        SlowWriteQueue slow = new SlowWriteQueue(tx, (k, d, a, v) -> { });
        Fakes.Motor m = new Fakes.Motor();
        CachedMotor motor = new CachedMotor(m, "intake", OutputCache.HUB_EH, false, false, Double.NaN, cache, faults,
                slow);
        Fakes.CrServo s = new Fakes.CrServo();
        CachedCrServo cr = new CachedCrServo(s, "turretA", OutputCache.HUB_CH, false, cache, faults, slow);
        tx.beginLoop();
        cache.beginLoop(1);
        motor.setPower(0.8);
        cr.setPower(0.8);
        tx.beginLoop();
        cache.beginLoop(2);
        motor.setPower(Double.NaN);
        cr.setPower(Double.POSITIVE_INFINITY);
        assertEquals("the motor does not keep 0.8", 0.0, m.powers.get(m.powers.size() - 1), 0.0);
        assertEquals("the CR servo does not keep 0.8", 0.0, s.powers.get(s.powers.size() - 1), 0.0);
        assertTrue(faults.count(motor.id) > 0);
    }
}
