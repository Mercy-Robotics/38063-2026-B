package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The Limelight pipeline switch and the IMU initialization block the loop, so they run only in INIT; a failed match read
 * keeps the last phase, so a running robot never looks like INIT.
 */
public class BlockingCallsTest extends HardwareTestBase {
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
    }

    @Test
    public void aSwitchIsTriedOncePerPeriodAndNeverWhileRunning() {
        Fakes.Limelight dev = new Fakes.Limelight();
        dev.switchAnswer = false;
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
    }

    @Test
    public void anImuReadCountsTwoTransactionsAndReinitIsRefusedWhileRunning() {
        Fakes.Imu dev = new Fakes.Imu();
        ImuIOHardware imu = new ImuIOHardware(dev, loop, tx, faults, slow);
        tx.beginLoop();
        loop.schedule.imu = true;
        imu.updateInputs(new ImuInputs());
        assertEquals("the quaternion and the rate", 2, tx.txOf(TxKind.I2C_READ));

        ImuOutputs out = new ImuOutputs();
        loop.phase = MatchInputs.Phase.RUNNING;
        out.requestReinit = true;
        imu.applyOutputs(out);
        assertEquals(0, slow.pending());
        out.requestReinit = false;
        imu.applyOutputs(out);
        loop.phase = MatchInputs.Phase.INIT;
        out.requestReinit = true;
        imu.applyOutputs(out);
        assertEquals("allowed in INIT", 1, slow.pending());
    }
}
