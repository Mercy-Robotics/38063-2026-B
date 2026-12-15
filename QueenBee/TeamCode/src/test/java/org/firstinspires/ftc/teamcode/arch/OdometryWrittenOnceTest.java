package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Method;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareFixture;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.localization.LocSignals;
import org.firstinspires.ftc.teamcode.localization.OdometryGuard;
import org.firstinspires.ftc.teamcode.localization.PinpointSetup;
import org.firstinspires.ftc.teamcode.localization.SpinFixtures;
import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.1 and 6.6.1, PORT-MAP.md F2 and 15, M1-PLAN.md G8 ("reset once, never write"), M3-PLAN.md 1.1:
 * over one OpMode the Pinpoint gets exactly one position write ({@code resetPosAndIMU}, asked by {@code GyroGuard} at the
 * first still zero after the INIT confirm), however long the request is held and however often the robot is re-confirmed,
 * moved, re-zeroed, or restarted; every later zero is a {@code recalibrateIMU}, counted apart; seeding the start pose
 * writes nothing to the device; and the odometry surface has no position setter at all.
 */
public class OdometryWrittenOnceTest {
    /** A mutable phase, as an OpMode shell would give it. */
    static final class Phase implements MatchSource {
        MatchInputs.Phase phase = MatchInputs.Phase.INIT;

        @Override
        public MatchInputs.Phase phase() {
            return phase;
        }

        @Override
        public boolean started() {
            return phase != MatchInputs.Phase.INIT;
        }

        @Override
        public boolean stopRequested() {
            return phase == MatchInputs.Phase.STOPPED;
        }

        @Override
        public MatchInputs.Kind kind() {
            return MatchInputs.Kind.AUTO;
        }
    }

    @Before
    public void setUp() {
        SpinFixtures.defaults();
    }

    /** The SPIN guards on the real odometry IO, in {@code Robot}'s order (CORE phase B wires the same into Robot). */
    static final class Guarded {
        final HardwareFixture hw = new HardwareFixture(null);
        final OdometryIO io = hw.odometry();
        final OdometryInputs in = new OdometryInputs();
        final OdometryOutputs out = new OdometryOutputs();
        final LoopContext ctx = new LoopContext();
        final LocSignals sig = new LocSignals();
        final OdometryGuard odom = new OdometryGuard(SpinFixtures.view());
        final PinpointSetup setup = new PinpointSetup(SpinFixtures.view());
        final GyroGuard gyro = new GyroGuard(SpinFixtures.view());

        void loops(int n) {
            for (int i = 0; i < n; i++) {
                hw.advanceMs(20);
                long now = hw.clock().nowNs();
                ctx.dtS = ctx.loopIndex == 0 ? 0.02 : (now - ctx.nowNs) * 1e-9;
                ctx.dtCappedS = ctx.dtS;
                ctx.nowNs = now;
                ctx.tS = now * 1e-9;
                ctx.loopIndex++;
                hw.parts().tx().beginLoop();
                io.updateInputs(in);
                sig.beginLoop();
                out.safe();
                odom.accept(in, ctx, sig);
                setup.process(in, gyro, ctx, out, sig);
                gyro.process(in, null, false, true, ctx, out, sig);
                hw.parts().slowWrites().beginLoop();
                io.applyOutputs(out);
                hw.parts().slowWrites().runOne();
            }
        }
    }

    @Test
    public void aWholeOpModeWithTheGuardsWritesExactlyOnePosition() {
        Guarded g = new Guarded();
        g.loops(50); // INIT before the confirm: nothing is zeroed
        assertEquals(0, g.hw.pinpointResets());
        g.gyro.initConfirm();
        g.loops(250);
        assertEquals("the first still zero is the one position write", 1, g.hw.pinpointResets());
        g.gyro.initConfirm(); // re-placed and re-confirmed
        g.loops(250);
        g.gyro.pinpointRestarted(); // a Pinpoint restart in INIT: settings again, re-zero once still
        g.loops(250);
        g.gyro.initConfirm();
        g.loops(100);
        g.gyro.start();
        g.loops(1500); // 30 s of AUTO
        assertEquals("exactly one position write per OpMode", 1, g.hw.pinpointResets());
        assertTrue("later zeros are recalibrations", g.hw.pinpointRecalibrations() >= 2);
    }

    @Test
    public void aWholeOpModeWithSeedsZerosOnceAndWritesNoPosition() {
        Phase phase = new Phase();
        HardwareFixture hw = new HardwareFixture(phase);
        Robot robot = new Robot(hw.parts(), hw.clock(), KineticPort.NONE, new RobotHooks());
        for (int i = 0; i < 200; i++) {
            hw.advanceMs(15);
            if (i == 0 || i == 10) {
                robot.seedPose(0.4, -1.2, Math.PI / 2); // the AUTO start pose, picked and re-picked in INIT (the confirm)
            }
            robot.update();
        }
        assertEquals("the INIT confirm zeros once the robot is still", 1, hw.pinpointResets());
        phase.phase = MatchInputs.Phase.RUNNING;
        for (int i = 0; i < 300; i++) {
            hw.advanceMs(15);
            robot.update();
        }
        phase.phase = MatchInputs.Phase.STOPPED;
        hw.advanceMs(15);
        robot.update();
        robot.stop();
        // Robot runs the SPIN guards (M3 phase B): the confirm zeros exactly once with resetPosAndIMU, nothing is zeroed
        // after START, and there is never a position write.
        assertEquals("one confirm, one zero", 1, hw.pinpointResets());
        assertEquals(0, hw.pinpointRecalibrations());
    }

    @Test
    public void reSeedingEveryFewLoopsNeverZerosAMovingConfirm() {
        Phase phase = new Phase();
        HardwareFixture hw = new HardwareFixture(phase);
        Robot robot = new Robot(hw.parts(), hw.clock(), KineticPort.NONE, new RobotHooks());
        for (int i = 0; i < 100; i++) {
            hw.advanceMs(15);
            if (i % 10 == 0) {
                robot.seedPose(0.4, -1.2, Math.PI / 2); // re-picked every 150 ms: the still timer never runs out
            }
            robot.update();
        }
        phase.phase = MatchInputs.Phase.RUNNING;
        for (int i = 0; i < 300; i++) {
            hw.advanceMs(15);
            robot.update();
        }
        robot.stop();
        assertEquals("no zero after START (6.6.1)", 0, hw.pinpointResets());
        assertEquals(0, hw.pinpointRecalibrations());
    }

    /** Runs the odometry IO the way Robot does: read, request (or not), write, safe defaults. */
    private static void loops(HardwareFixture hw, OdometryIO io, int n, boolean reset, boolean recalibrate) {
        OdometryInputs in = new OdometryInputs();
        OdometryOutputs out = new OdometryOutputs();
        for (int i = 0; i < n; i++) {
            hw.advanceMs(15);
            hw.parts().tx().beginLoop();
            io.updateInputs(in);
            out.safe();
            out.requestResetPosAndImu = reset;
            out.requestRecalibrateImu = recalibrate;
            hw.parts().slowWrites().beginLoop();
            io.applyOutputs(out);
            hw.parts().slowWrites().runOne();
        }
    }

    @Test
    public void aHeldResetRequestWritesExactlyOnce() {
        HardwareFixture hw = new HardwareFixture(null);
        OdometryIO io = hw.odometry();
        loops(hw, io, 40, false, false); // INIT setup writes drain first
        loops(hw, io, 50, true, false); // GyroGuard holds the request while it waits for the device
        loops(hw, io, 50, false, false);
        assertEquals(1, hw.pinpointResets());
        assertEquals(0, hw.pinpointRecalibrations());
    }

    @Test
    public void recalibrationIsCountedApartFromThePositionWrite() {
        HardwareFixture hw = new HardwareFixture(null);
        OdometryIO io = hw.odometry();
        loops(hw, io, 40, false, false);
        loops(hw, io, 5, true, false);
        loops(hw, io, 5, false, false);
        loops(hw, io, 5, false, true);
        assertEquals(1, hw.pinpointResets());
        assertEquals(1, hw.pinpointRecalibrations());
        assertEquals(2, hw.pinpointWrites());
    }

    @Test
    public void eachWriteIsOneSlowWriteTransaction() {
        HardwareFixture hw = new HardwareFixture(null);
        OdometryIO io = hw.odometry();
        loops(hw, io, 40, false, false);
        long before = hw.parts().tx().txCumulative(TxKind.SLOW_WRITE);
        loops(hw, io, 3, true, false);
        assertEquals(1, hw.parts().tx().txCumulative(TxKind.SLOW_WRITE) - before);
    }

    @Test
    public void theOdometrySurfaceHasNoPositionSetter() {
        for (Method m : OdometryIO.class.getMethods()) {
            String n = m.getName().toLowerCase(java.util.Locale.ROOT);
            assertTrue(m.getName(), !n.contains("setpos") && !n.contains("setpose") && !n.contains("setheading"));
        }
        for (java.lang.reflect.Field f : OdometryOutputs.class.getFields()) {
            String n = f.getName().toLowerCase(java.util.Locale.ROOT);
            assertTrue(f.getName(), !n.startsWith("pos") && !n.contains("heading") && !n.startsWith("x")
                    && !n.startsWith("y"));
        }
    }
}
