package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.Map;
import java.util.function.Predicate;

import org.junit.Test;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.Ports;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/** Every device missing, one at a time: INIT never throws, its IO reads disconnected, and the health report names it. */
public class HardwarePartsTest {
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
        return new HardwareParts(src, clock, RUNNING);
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
    public void aFullRobotHasOnlyTheFieldPlaceholders() {
        HardwareParts parts = build(new Fakes.Source(), new Fakes.FakeClock(), null);
        assertEquals(FieldConfig.UNMEASURED_COUNT, parts.health().size());
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            HealthReport.Finding f = parts.health().get(i);
            assertEquals(HealthReport.Level.PLACEHOLDER, f.level);
            assertEquals("field " + FieldConfig.unmeasuredKey(i) + " [MEASURE]", f.what);
        }
    }

    @Test
    public void everyDeviceCanBeMissingWithoutAThrow() {
        Fakes.Source probe = new Fakes.Source();
        build(probe, new Fakes.FakeClock(), null);
        for (String missing : probe.lookups) {
            Fakes.FakeClock clock = new Fakes.FakeClock();
            HardwareParts parts = build(new Fakes.Source(), clock, missing);
            run(parts, clock, 30).stop();
            if (!missing.startsWith("pad")) {
                String device = missing.equals("CH") ? "Control Hub" : missing.equals("EH") ? "Expansion Hub" : missing;
                assertTrue(missing + " is named in the health report", named(parts.health(), device));
            }
        }
        Fakes.FakeClock clock = new Fakes.FakeClock();
        Fakes.Source none = new Fakes.Source();
        none.missing.addAll(probe.lookups);
        HardwareParts empty = new HardwareParts(none, clock, null);
        run(empty, clock, 30).stop();
        assertTrue(empty.health().hasFatal());
    }

    @Test
    public void aBallSensorThatIsNotSetUpWarnsTheDriverWhileItLasts() {
        Fakes.Source src = new Fakes.Source();
        Fakes.FakeClock clock = new Fakes.FakeClock();
        HardwareParts parts = build(src, clock, null);
        Robot robot = run(parts, clock, 30);
        int id = robot.alerts().find("S1_NOT_WORKING_COUNT_THE_BALLS");
        assertFalse(robot.alerts().isActive(id));
        IndexerOutputs on = new IndexerOutputs();
        on.s1Enabled = true; // the empty robot's outputs leave S1 off
        src.color.fast = false;
        parts.indexer().applyOutputs(on);
        clock.nowNs += 15_000_000L;
        robot.update();
        assertTrue(robot.alerts().isActive(id));
        src.color.fast = true;
        parts.indexer().applyOutputs(on);
        clock.nowNs += 15_000_000L;
        robot.update();
        assertFalse(robot.alerts().isActive(id));
        robot.stop();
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

    private static void assertDisconnected(String missing, Predicate<Inputs> connected) {
        Fakes.FakeClock clock = new Fakes.FakeClock();
        HardwareParts parts = build(new Fakes.Source(), clock, missing);
        Robot robot = run(parts, clock, 5);
        assertFalse(missing + " reads disconnected", connected.test(robot.inputs()));
    }

    /** In the configuration, but no portal can be built (here: no Android camera). */
    @Test
    public void aWebcamWhosePipelineFailedReadsDisconnectedAndIsNamed() {
        Fakes.Source src = new Fakes.Source();
        src.webcamName = (WebcamName) Proxy.newProxyInstance(WebcamName.class.getClassLoader(),
                new Class<?>[] {WebcamName.class}, (p, m, a) -> null);
        Fakes.FakeClock clock = new Fakes.FakeClock();
        HardwareParts parts = build(src, clock, null);
        Robot robot = run(parts, clock, 5);
        assertFalse(robot.inputs().webcam.connected);
        assertEquals(1, parts.health().count(HealthReport.Level.WARNING));
        HealthReport.Finding f = parts.health().get(0);
        assertEquals("Webcam 1 did not start", f.what);
        assertTrue("a robot without a camera may still start", parts.health().startAllowed());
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
        assertFalse(src.pinpoint.writes.toString(), src.pinpoint.writes.contains("reset"));
        assertFalse(src.pinpoint.writes.toString(), src.pinpoint.writes.contains("recalibrate"));
        for (Map.Entry<String, Fakes.Servo> e : src.servos.entrySet()) {
            assertTrue(e.getKey() + ": no PWM enable in INIT", e.getValue().pwm.isEmpty());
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

    @Test
    public void oneFailedFrontReadAwayFromAWallIsNotFinal() {
        Fakes.FakeClock clock = new Fakes.FakeClock();
        Fakes.Source src = new Fakes.Source();
        Robot robot = run(build(src, clock, null), clock, 70); // no pose: no wall is known to be near
        assertTrue(robot.inputs().walls.connected[0]);
        src.range.fail = true;
        int polls = src.range.polls;
        // one poll fails, as when it happens at a wall that the robot then leaves
        robot.inputs().walls.connected[0] = false;
        loops(robot, clock, 60);
        assertFalse(robot.inputs().walls.connected[0]);
        assertEquals("a slow retry: one poll in 60 loops", polls + 1, src.range.polls);
        src.range.fail = false;
        src.range.status = 4; // a new reading: an unplugged sensor reads as 0
        loops(robot, clock, 60);
        assertTrue("back after one good poll", robot.inputs().walls.connected[0]);
        loops(robot, clock, 120);
        assertEquals("and no more polls", polls + 2, src.range.polls);
    }

    private static void loops(Robot robot, Fakes.FakeClock clock, int n) {
        for (int i = 0; i < n; i++) {
            clock.nowNs += 15_000_000L;
            robot.update();
        }
    }
}
