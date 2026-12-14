package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Method;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareFixture;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.1 and 6.6.1, PORT-MAP.md F2 and 15, M1-PLAN.md G8 ("reset once, never write"): over one OpMode the
 * Pinpoint gets at most one position write ({@code resetPosAndIMU}, exactly one once {@code GyroGuard} asks in M3),
 * however long the request is held; {@code recalibrateIMU} is counted apart; seeding the start pose writes nothing to the
 * device; and the odometry surface has no position setter at all.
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

    @Test
    public void aWholeOpModeWithSeedsWritesNoPosition() {
        Phase phase = new Phase();
        HardwareFixture hw = new HardwareFixture(phase);
        Robot robot = new Robot(hw.parts(), hw.clock(), KineticPort.NONE, new RobotHooks());
        for (int i = 0; i < 100; i++) {
            hw.advanceMs(15);
            if (i % 10 == 0) {
                robot.seedPose(0.4, -1.2, Math.PI / 2); // the AUTO start pose, picked and re-picked in INIT
            }
            robot.update();
        }
        phase.phase = MatchInputs.Phase.RUNNING;
        for (int i = 0; i < 300; i++) {
            hw.advanceMs(15);
            robot.update();
        }
        phase.phase = MatchInputs.Phase.STOPPED;
        hw.advanceMs(15);
        robot.update();
        robot.stop();
        assertTrue("at most one position write per OpMode", hw.pinpointResets() <= 1);
        assertEquals("nothing asks in M1, so nothing reaches the device", 0, hw.pinpointWrites());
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
