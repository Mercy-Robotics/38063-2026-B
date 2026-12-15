package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.junit.Test;

/**
 * M1-PLAN.md section 4 {@code HardwarePartsTest}; ARCHITECTURE.md 7.1: every one of the 16 IOs is built and runs with
 * its device missing (one at a time): INIT never throws, the IO reads disconnected, and the health report names the
 * device and its port. A full robot builds with no finding but the shovel's [WAIT SHOVEL-SPEC-v2] placeholder.
 */
public class HardwarePartsTest {
    /** One device per IO (the IO each one stands for is in the comment). */
    static final List<String> ONE_PER_IO = Arrays.asList(
            "EH", // hub
            Ports.FRONT_LEFT, // drive
            Ports.PINPOINT, // odometry
            Ports.IMU, // imu
            Ports.TURRET_A, // turret
            Ports.FLYWHEEL, // shooter
            Ports.LIFT, // lift
            Ports.INDEXER, // indexer
            Ports.INTAKE, // intake
            Ports.SHOVEL, // shovel
            Ports.WALL_FRONT, // walls
            Ports.LIMELIGHT, // limelight
            Ports.WEBCAM, // webcam
            Ports.LED, // led
            "pad1", // gamepads
            "match"); // match (no MatchSource)

    /** A match source that is RUNNING, so Robot applies every output. */
    static final MatchSource RUNNING = new MatchSource() {
        @Override
        public MatchInputs.Phase phase() {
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
    };

    private static HardwareParts build(Fakes.Source src, Fakes.FakeClock clock, String missing) {
        if (missing != null) {
            src.missing.add(missing);
        }
        return new HardwareParts(src, clock, "match".equals(missing) ? null : RUNNING);
    }

    private static Robot run(HardwareParts parts, Fakes.FakeClock clock, int loops) {
        Robot robot = new Robot(parts, clock, KineticPort.NONE, new RobotHooks());
        for (int i = 0; i < loops; i++) {
            clock.nowNs += 15_000_000L;
            robot.update();
        }
        return robot;
    }

    private static boolean named(HealthReport h, String device) {
        for (int i = 0; i < h.size(); i++) {
            if (h.get(i).what.startsWith(device + " not found")) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void aFullRobotHasOnlyTheShovelAndFieldPlaceholders() {
        HardwareParts parts = build(new Fakes.Source(), new Fakes.FakeClock(), null);
        assertEquals(1 + FieldConfig.UNMEASURED_COUNT, parts.health().size());
        assertEquals(HealthReport.Level.PLACEHOLDER, parts.health().get(0).level);
        assertTrue(parts.health().get(0).what.contains("WAIT SHOVEL-SPEC-v2"));
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            HealthReport.Finding f = parts.health().get(1 + i);
            assertEquals(HealthReport.Level.PLACEHOLDER, f.level);
            assertEquals("field " + FieldConfig.unmeasuredKey(i) + " [MEASURE]", f.what);
        }
    }

    @Test
    public void everyIoRunsWithItsDeviceMissing() {
        for (String missing : ONE_PER_IO) {
            Fakes.FakeClock clock = new Fakes.FakeClock();
            HardwareParts parts = build(new Fakes.Source(), clock, missing);
            Robot robot = run(parts, clock, 60);
            robot.stop();
            if (!"match".equals(missing) && !"pad1".equals(missing)) {
                assertTrue(missing + " is named in the health report", named(parts.health(), missing)
                        || "EH".equals(missing) && named(parts.health(), "Expansion Hub"));
            }
        }
    }

    @Test
    public void everyDeviceCanBeMissingWithoutAThrow() {
        Fakes.Source probe = new Fakes.Source();
        build(probe, new Fakes.FakeClock(), null);
        for (String missing : probe.lookups) {
            Fakes.FakeClock clock = new Fakes.FakeClock();
            run(build(new Fakes.Source(), clock, missing), clock, 30).stop();
        }
        Fakes.FakeClock clock = new Fakes.FakeClock();
        Fakes.Source none = new Fakes.Source();
        none.missing.addAll(probe.lookups);
        HardwareParts empty = new HardwareParts(none, clock, null);
        run(empty, clock, 30).stop();
        assertTrue(empty.health().hasFatal());
    }

    @Test
    public void theMissingIoReadsDisconnected() {
        assertDisconnected(Ports.PINPOINT, in -> in.odometry.connected);
        assertDisconnected(Ports.FRONT_LEFT, in -> in.drive.connected);
        assertDisconnected(Ports.FLYWHEEL, in -> in.shooter.connected);
        assertDisconnected(Ports.LIFT, in -> in.lift.connected);
        assertDisconnected(Ports.INDEXER, in -> in.indexer.connected);
        assertDisconnected(Ports.INTAKE, in -> in.intake.connected);
        assertDisconnected(Ports.SHOVEL, in -> in.shovel.connected);
        assertDisconnected(Ports.TURRET_A, in -> in.turret.connected);
        assertDisconnected(Ports.LIMELIGHT, in -> in.limelight.connected);
        assertDisconnected(Ports.WEBCAM, in -> in.webcam.connected);
        assertDisconnected(Ports.LED, in -> in.led.connected);
        assertDisconnected(Ports.WALL_FRONT, in -> in.walls.connected[0]);
        assertDisconnected("pad1", in -> in.gamepad.connected[0]);
    }

    interface Flag {
        boolean of(Inputs in);
    }

    private static void assertDisconnected(String missing, Flag flag) {
        Fakes.FakeClock clock = new Fakes.FakeClock();
        HardwareParts parts = build(new Fakes.Source(), clock, missing);
        Robot robot = run(parts, clock, 5);
        assertFalse(missing + " reads disconnected", flag.of(robot.inputs()));
    }

    @Test
    public void theFatalDevicesAreFatal() {
        for (String fatal : new String[] {Ports.FRONT_LEFT, Ports.BACK_LEFT, Ports.FRONT_RIGHT, Ports.BACK_RIGHT,
                Ports.PINPOINT, "CH"}) {
            HardwareParts parts = build(new Fakes.Source(), new Fakes.FakeClock(), fatal);
            assertTrue(fatal, parts.health().hasFatal());
        }
        assertFalse(build(new Fakes.Source(), new Fakes.FakeClock(), Ports.FLYWHEEL).health().hasFatal());
    }

    @Test
    public void theFindingNamesThePort() {
        HardwareParts parts = build(new Fakes.Source(), new Fakes.FakeClock(), Ports.PINPOINT);
        HealthReport.Finding f = parts.health().get(0);
        assertEquals("pinpoint not found", f.what);
        assertEquals("check CH I2C 3 cable and config name", f.fix);
    }

    @Test
    public void initQueuesTheSetupWritesAndNoPinpointWrite() {
        Fakes.Source src = new Fakes.Source();
        HardwareParts parts = build(src, new Fakes.FakeClock(), null);
        assertEquals("8 motor modes, 4 EH alerts, the IMU; no servo PWM enable (nothing moves in INIT)", 13,
                parts.slowWrites().pending());
        Fakes.FakeClock clock = new Fakes.FakeClock();
        run(new HardwareParts(src, clock, null), clock, 40);
        assertEquals(1, src.imu.inits);
        assertEquals(6.0, src.motors.get(Ports.FLYWHEEL).alertA, 0.0);
        assertTrue("no current alert on a CH motor", Double.isNaN(src.motors.get(Ports.FRONT_LEFT).alertA));
        // M3: PinpointSetup writes the settings in INIT (LOCALIZATION.md 6.6.2); nothing zeros without the INIT confirm
        assertFalse(src.pinpoint.writes.toString(), src.pinpoint.writes.contains("reset"));
        assertFalse(src.pinpoint.writes.toString(), src.pinpoint.writes.contains("recalibrate"));
        for (Map.Entry<String, Fakes.Servo> e : src.servos.entrySet()) {
            assertEquals(e.getKey() + ": no PWM enable in INIT", 0, e.getValue().pwmEnables);
        }
        for (Map.Entry<String, Fakes.CrServo> e : src.crServos.entrySet()) {
            assertEquals(e.getKey() + ": no PWM enable in INIT", 0, e.getValue().pwmEnables);
        }
    }

    @Test
    public void aLoopCostsOneBulkReadPerHubAndOnePinpointRead() {
        Fakes.FakeClock clock = new Fakes.FakeClock();
        HardwareParts parts = build(new Fakes.Source(), clock, null);
        run(parts, clock, 3);
        assertEquals(2, parts.tx().txOf(TxKind.BULK));
        assertTrue(parts.tx().txOf(TxKind.I2C_READ) >= 1);
    }

    @Test
    public void theFrontLeftMotorIsTheTurretEncoder() {
        Fakes.Source src = new Fakes.Source();
        src.motors.get(Ports.FRONT_LEFT).position = 321;
        Fakes.FakeClock clock = new Fakes.FakeClock();
        Robot robot = run(build(src, clock, null), clock, 2);
        assertTrue("frontLeft is REVERSE in the generated config", src.motors.get(Ports.FRONT_LEFT).reversed);
        assertEquals(321, robot.inputs().turret.rawCounts);
    }
}
