package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

public class RobotLoopTest {
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private final CountingKineticPort kinetic = new CountingKineticPort();

    /** Asks for full power every loop: what must not reach the robot in INIT. */
    private static final DriveStep FULL_POWER =
            (in, state, ctx, out) -> out.setAll(1.0, 1.0, 1.0, 1.0, DriveOutputs.Source.PEDRO);

    private Robot robot(DriveStep drive) {
        return new Robot(parts, clock, clock, kinetic, new RobotHooks().withDrive(drive));
    }

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(15);
            r.update();
        }
    }

    @Test
    public void nothingMovesInInit() {
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        parts.script.gamepad.leftY[0] = -1.0;
        Robot r = robot(FULL_POWER);
        loops(r, 50);
        assertEquals(50, parts.writes("drive"));
        assertTrue("drive is written as zero", parts.written.drive.isZero());
        for (String io : new String[] {"turret", "shooter", "lift", "indexer", "intake", "shovel"}) {
            assertEquals(io + " is never written in INIT", 0, parts.writes(io));
        }
        assertEquals(50, parts.writes("led"));
        assertEquals(50, parts.writes("odometry"));
        assertEquals(0, r.state().loopsSinceStart);
    }

    @Test
    public void theFrontRangeSensorIsReadInInitAndNearAWall() {
        parts.script.match.phase = MatchInputs.Phase.INIT;
        Robot r = robot(FULL_POWER);
        int armed = 0;
        for (int i = 0; i < 2 * Robot.FRONT_INIT_LOOPS; i++) {
            loops(r, 1);
            armed += parts.written.walls.frontArmed ? 1 : 0;
        }
        assertEquals("INIT, for the check with a tape: two polls", 2 * I2cSchedule.FRONT_MOD, armed);
        RobotState s = new RobotState();
        s.xM = 0.4;
        s.yM = 1.2;
        s.headingRad = Math.PI;
        assertEquals(0.4, Robot.wallAheadM(s), 1e-9);
        s.headingRad = -Math.PI / 2.0;
        assertEquals(1.2, Robot.wallAheadM(s), 1e-9);
        s.headingRad = 0.0;
        assertTrue("the far wall is out of reach", Robot.wallAheadM(s) > Robot.FRONT_ARM_M);
        s.xM = Double.NaN;
        assertFalse("no pose: not read", Robot.wallAheadM(s) < Robot.FRONT_ARM_M);
    }

    @Test
    public void theFrontSensorIsReadNearAWallWhileDockingAndSlowlyWhenDisconnected() {
        int f = WallSensorInputs.FRONT;
        double[] x = {0.5};
        SuperState.Shovel[] shovel = {SuperState.Shovel.STOW};
        Robot r = robot((in, state, ctx, out) -> { // the last step before the outputs: sets the pose and the shovel
            state.xM = x[0];
            state.yM = 1.8;
            state.headingRad = Math.PI;
            state.sup.shovel = shovel[0];
        });
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.walls.connected[f] = true;
        loops(r, 3);
        assertTrue("near a wall", parts.written.walls.frontArmed);
        assertFalse(parts.written.walls.docking);
        x[0] = 1.8;
        for (int i = 0; i < 2 * Robot.FRONT_RETRY_LOOPS; i++) {
            loops(r, 1);
            assertFalse("away from every wall", parts.written.walls.frontArmed);
        }
        shovel[0] = SuperState.Shovel.DOCK;
        loops(r, 1);
        assertTrue("while docking", parts.written.walls.frontArmed && parts.written.walls.docking);
        shovel[0] = SuperState.Shovel.STOW;
        parts.script.walls.connected[f] = false;
        int armed = 0;
        for (int i = 0; i < Robot.FRONT_RETRY_LOOPS; i++) {
            loops(r, 1);
            armed += parts.written.walls.frontArmed ? 1 : 0;
        }
        assertEquals("disconnected: long enough for one poll", I2cSchedule.FRONT_MOD, armed);
    }

    @Test
    public void staggeredEnablesAtStart() {
        parts.script.match.phase = MatchInputs.Phase.INIT;
        Robot r = robot(FULL_POWER);
        loops(r, 3);
        parts.script.match.phase = MatchInputs.Phase.RUNNING;

        loops(r, 1); // drive and turret
        assertEquals(1, r.state().loopsSinceStart);
        assertEquals(4, parts.writes("drive"));
        assertEquals(1, parts.writes("turret"));
        assertEquals(1.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
        for (String io : new String[] {"shooter", "indexer", "intake", "shovel", "lift"}) {
            assertEquals(io, 0, parts.writes(io));
        }

        loops(r, 1); // servos, with the big motors held at 0
        assertEquals(1, parts.writes("shooter"));
        assertEquals(1, parts.writes("indexer"));
        assertEquals(1, parts.writes("intake"));
        assertEquals(1, parts.writes("shovel"));
        assertEquals(0, parts.writes("lift"));
        assertEquals(0.0, parts.written.shooter.wheelPower, 0.0);
        assertEquals(0.0, parts.written.intake.rollerPower, 0.0);
        assertEquals(0.0, parts.written.indexer.rollerPower, 0.0);

        loops(r, 1); // everything
        assertEquals(1, parts.writes("lift"));
        assertEquals(2, parts.writes("shooter"));
        loops(r, 10);
        assertEquals(11, parts.writes("lift"));
    }

    @Test
    public void aDriveExceptionLeavesTheRobotOnSticks() {
        parts.script.gamepad.leftY[0] = -0.5; // forward
        Robot r = robot((in, state, ctx, out) -> {
            out.setAll(0.9, 0.9, 0.9, 0.9, DriveOutputs.Source.PEDRO);
            throw new IllegalStateException("follower");
        });
        loops(r, 1);
        assertTrue(r.phaseGuard().sticksOnly());
        assertTrue("the failing loop sends zero drive", parts.written.drive.isZero());
        assertTrue(r.alerts().isActive(r.phaseGuard().alertId(LoopSection.DRIVE)));
        loops(r, 5);
        assertEquals("the broken step is not called again", 1, r.phaseGuard().faults(LoopSection.DRIVE));
        assertTrue(r.state().sticksOnly);
        assertEquals(DriveOutputs.Source.STICKS, parts.written.drive.source);
        assertEquals(0.5, parts.written.drive.power(DriveOutputs.FL), 1e-12);
        assertEquals(0.5, parts.written.drive.power(DriveOutputs.BR), 1e-12);
    }

    /** Asks for FLOAT, as Pedro's drivetrain does on every path. */
    private static final DriveStep FLOAT_FULL_POWER = (in, state, ctx, out) -> {
        out.setAll(1.0, 1.0, 1.0, 1.0, DriveOutputs.Source.PEDRO);
        out.brake = false;
    };

    @Test
    public void everySafeDriveIsBrake() {
        // A FLOAT left by a path must not let a fault or STOP coast the robot.
        Robot r = robot(FLOAT_FULL_POWER);
        loops(r, 3);
        assertFalse("the step's FLOAT reaches the drive while it drives", parts.written.drive.brake);
        parts.throwOn = "read:turret";
        loops(r, 1);
        assertTrue(parts.written.drive.isZero());
        assertTrue("a failed step's safe drive is BRAKE", parts.written.drive.brake);
        parts.throwOn = null;
        loops(r, 1);
        assertFalse(parts.written.drive.brake);
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(r, 1);
        assertTrue(parts.written.drive.isZero());
        assertTrue("STOP sends BRAKE", parts.written.drive.brake);
    }

    @Test
    public void sticksDriveNothingInAuto() {
        parts.script.match.opModeKind = MatchInputs.Kind.AUTO;
        parts.script.gamepad.connected[0] = true;
        parts.script.gamepad.leftY[0] = -1.0;
        Robot r = new Robot(parts, clock, clock, kinetic, new RobotHooks());
        loops(r, 5);
        assertTrue("no stick drive in AUTO, default or fallback", parts.written.drive.isZero());
        assertTrue(parts.written.drive.brake);
    }

    @Test
    public void theSeedIsALoggedInputAppliedOnTheNextRead() {
        parts.script.odometry.xMm = 100.0;
        Robot r = robot(FULL_POWER);
        loops(r, 2);
        assertEquals(0, r.inputs().match.seedSeq);
        r.seedPose(1.0, 2.0, 0.5);
        assertFalse("nothing changes before the next step 3", r.state().poseValid);
        loops(r, 1);
        assertEquals(1, r.inputs().match.seedSeq);
        assertEquals(1.0, r.inputs().match.seedXM, 0.0);
        assertEquals(2.0, r.inputs().match.seedYM, 0.0);
        assertEquals(0.5, r.inputs().match.seedHeadingRad, 0.0);
        assertTrue(r.state().poseValid);
        assertEquals(0.5, r.state().headingRad, 1e-9);
        loops(r, 1);
        assertEquals("the request stays in the inputs", 1, r.inputs().match.seedSeq);
        assertFalse("but is applied once", r.state().poseSeededThisLoop);
    }

    @Test
    public void aTunableEditDuringTheLoopIsUsedAndLoggedTogether() {
        // An edit that lands after step 3 is not seen until the next step 3, which also logs it, so replay matches.
        double old = QbTuning.DrivePath.LEG_SETTLE_S;
        final double[] seen = new double[2];
        final int[] calls = new int[1];
        DriveStep editing = (in, state, ctx, out) -> {
            int slot = state.tuning.slotOf("DrivePath.LEG_SETTLE_S", 0);
            if (calls[0] == 0) {
                QbTuning.DrivePath.LEG_SETTLE_S = old + 0.5;
                TuningShadow.bump();
            }
            if (calls[0] < 2) {
                seen[calls[0]] = state.tuning.getDouble(slot);
            }
            calls[0]++;
        };
        try {
            Robot r = robot(editing);
            loops(r, 1);
            assertEquals("not logged on the loop it landed in", 0, r.inputs().tuning.count);
            assertEquals("and not used either", old, seen[0], 0.0);
            loops(r, 1);
            assertEquals("logged on the next loop", 1, r.inputs().tuning.count);
            assertEquals("and used from that loop", old + 0.5, seen[1], 0.0);
        } finally {
            QbTuning.DrivePath.LEG_SETTLE_S = old;
            TuningShadow.bump();
        }
    }

    @Test
    public void aReadFailureSendsSafeMechanismsAndZeroDrive() {
        Robot r = robot(FULL_POWER);
        loops(r, 5);
        assertEquals(1.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
        parts.throwOn = "read:turret";
        loops(r, 1);
        assertTrue(parts.written.drive.isZero());
        assertEquals(0.0, parts.written.turret.power, 0.0);
        assertFalse(parts.written.shovel.commanded);
        assertEquals(1, r.phaseGuard().faults(LoopSection.READ));
        parts.throwOn = null;
        loops(r, 1);
        assertEquals("the next loop runs normally", 1.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
    }

    @Test
    public void aNanDrivePowerIsZeroAndRaisesDriveNanOnce() {
        Robot r = robot((in, state, ctx, out) ->
                out.setAll(Double.NaN, 0.2, 0.2, 0.2, DriveOutputs.Source.PEDRO));
        loops(r, 10);
        assertEquals(0.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
        assertEquals(0.2, parts.written.drive.power(DriveOutputs.BL), 0.0);
        int id = r.alerts().find("DRIVE_NAN");
        assertTrue(r.alerts().isActive(id));
        assertEquals("PEDRO", r.alerts().detail(id));
    }

    @Test
    public void kineticLifecycleAndOneLoopCallPerUpdate() {
        Robot r = robot(FULL_POWER);
        assertEquals(1, kinetic.setupOnce);
        assertEquals(1, kinetic.forOpMode);
        loops(r, 7);
        assertEquals(7, kinetic.loops);
        assertEquals("loop() is the last Kinetic call", "loop", kinetic.calls.get(kinetic.calls.size() - 1));
        r.stop();
        assertEquals(1, kinetic.afterOpMode);
    }

    @Test
    public void aKineticFailureTurnsKineticOffNotTheRobot() {
        Robot r = robot(FULL_POWER);
        kinetic.throwOnLoop = new IllegalStateException("socket");
        loops(r, 3);
        assertEquals("Kinetic is off after its first failure", 1, kinetic.loops);
        assertEquals(1.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
    }

    @Test
    public void theClockIsReadOncePerLoop() {
        Robot r = robot(FULL_POWER);
        loops(r, 12);
        assertEquals(12, clock.clockReads);
        assertEquals(11, r.loopContext().loopIndex);
    }

    @Test
    public void thePoseSeedLoopIsMarked() {
        parts.script.odometry.xMm = 100.0;
        parts.script.odometry.yMm = 0.0;
        Robot r = robot(FULL_POWER);
        loops(r, 2);
        assertFalse("no pose before the seed", r.state().poseValid);
        r.seedPose(1.0, 2.0, 0.0);
        loops(r, 1);
        assertTrue(r.state().poseSeededThisLoop);
        assertTrue(r.state().poseValid);
        long seeded = r.state().poseSeededLoop;
        assertEquals(r.loopContext().loopIndex, seeded);
        assertEquals(1.0, r.state().xM, 1e-9);
        assertEquals(2.0, r.state().yM, 1e-9);
        loops(r, 1);
        assertFalse(r.state().poseSeededThisLoop);
        assertEquals(seeded, r.state().poseSeededLoop);
    }

    @Test
    public void aRecorderFailureTurnsLoggingOffForTheOpMode() {
        final int[] calls = new int[1];
        InputRecorder bad = new InputRecorder() {
            @Override
            public void recordInputs(LoopContext ctx, Inputs in) {
                calls[0]++;
                throw new IllegalStateException("disk");
            }

            @Override
            public void recordOutputs(LoopContext ctx, Outputs out) {
                calls[0]++;
            }
        };
        Robot r = new Robot(parts, clock, clock, kinetic, new RobotHooks().withDrive(FULL_POWER).withRecorder(bad));
        loops(r, 4);
        assertEquals(1, calls[0]);
        assertEquals(1.0, parts.written.drive.power(DriveOutputs.FL), 0.0);
    }

    @Test
    public void afterStopEveryIoGetsItsSafeOutput() {
        Robot r = robot(FULL_POWER);
        loops(r, 5);
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(r, 1);
        assertTrue(parts.written.drive.isZero());
        assertEquals("k = 3, 4, 5, then the stop", 4, parts.writes("lift"));
        assertFalse(parts.written.shovel.commanded);
        assertEquals(0.0, parts.written.shooter.wheelPower, 0.0);
    }
}
