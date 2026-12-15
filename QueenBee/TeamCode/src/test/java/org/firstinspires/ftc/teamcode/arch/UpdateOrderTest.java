package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.1 (G13): every recorded call of one loop happens in its ARCHITECTURE.md 5.1 step and in step order;
 * the reads and the writes keep their fixed order; the clock is read once; {@code Kinetic.loop()} is called once, last
 * but the timer; a section supplier tags each call.
 */
public class UpdateOrderTest {
    private static final String[] READS = {"hub", "drive", "odometry", "imu", "turret", "shooter", "lift", "indexer",
            "intake", "shovel", "walls", "limelight", "webcam", "led", "gamepad", "match"};
    private static final String[] WRITES = {"drive", "turret", "shooter", "indexer", "intake", "shovel", "lift",
            "odometry", "imu", "walls", "limelight", "webcam", "led", "gamepad"};

    @Test
    public void everyCallHappensInItsStepAndInOrder() {
        final FakeParts parts = new FakeParts();
        TestClock clock = new TestClock();
        KineticPort kinetic = new KineticPort() {
            @Override
            public void setupOnce() {
            }

            @Override
            public void forOpMode(Clock c) {
            }

            @Override
            public void afterOpMode() {
            }

            @Override
            public void loop() {
                parts.record("kinetic:loop");
            }

            @Override
            public void inputs(String group, Object o) {
                parts.record("kinetic:inputs");
            }

            @Override
            public void pose(String topic, double xM, double yM, double h, String frame) {
            }

            @Override
            public void competitionMode(boolean on) {
            }

            @Override
            public boolean isCompetitionMode() {
                return false;
            }

            @Override
            public void pedroAdapter(Object f) {
            }
        };
        RobotHooks hooks = new RobotHooks(new RequestSource() {
            @Override
            public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
                parts.record("intent");
            }
        }, new DriveStep() {
            @Override
            public void step(Inputs in, RobotState s, LoopContext ctx, DriveOutputs out) {
                parts.record("driveStep");
            }
        }, new InputRecorder() {
            @Override
            public void recordInputs(LoopContext ctx, Inputs in) {
                parts.record("recordInputs");
            }

            @Override
            public void recordOutputs(LoopContext ctx, Outputs out) {
                parts.record("recordOutputs");
            }
        });
        final Robot robot = new Robot(parts, clock, clock, kinetic, hooks);
        parts.sectionSource = robot::currentSection;
        for (int i = 0; i < 4; i++) { // reach the fully enabled loop (k = 3) and one more
            clock.advanceMs(15);
            parts.events.clear();
            robot.update();
        }
        assertEquals(4, clock.clockReads);

        List<String> e = parts.events;
        List<String> expected = new ArrayList<>();
        expected.add("BULK_CLEAR bulkClear");
        for (String r : READS) {
            expected.add("READ read:" + r);
        }
        expected.add("RECORD_INPUTS recordInputs");
        expected.add("INTENT intent");
        expected.add("DRIVE driveStep");
        for (String w : WRITES) {
            expected.add("WRITE write:" + w);
        }
        expected.add("RECORD_OUTPUTS recordOutputs");
        expected.add("PUBLISH kinetic:inputs");
        expected.add("PUBLISH kinetic:inputs");
        expected.add("PUBLISH kinetic:inputs"); // M4: Shot/Solution
        expected.add("PUBLISH kinetic:inputs"); // M4: Shot/Fire
        expected.add("KINETIC_LOOP kinetic:loop");
        assertEquals(expected, e);

        int last = -1;
        for (String ev : e) {
            int step = LoopSection.valueOf(ev.substring(0, ev.indexOf(' '))).step();
            assertTrue(ev + " out of step order", step >= last);
            last = step;
        }
        assertEquals(LoopSection.values().length, robot.phaseGuard().orderCount());
        for (int i = 0; i < robot.phaseGuard().orderCount(); i++) {
            assertEquals(i + 1, robot.phaseGuard().orderAt(i).step());
        }
    }
}
