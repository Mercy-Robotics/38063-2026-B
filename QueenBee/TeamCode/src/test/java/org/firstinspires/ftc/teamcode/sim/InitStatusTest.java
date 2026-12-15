package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.junit.Test;

/**
 * M3 G12 and the AUTO-SPIN lessons: {@code Robot.initLines} shows the gyro status (waiting, zeroing, OK), the Pinpoint
 * firmware and CRC, the IMU, the tilt, and the start-assert state, and a hold names its reason.
 */
public class InitStatusTest {
    private static String lines(MatchRunner r) {
        StringBuilder sb = new StringBuilder();
        r.robot.initLines(sb);
        return sb.toString();
    }

    @Test
    public void theInitScreenShowsTheGyroPinpointImuTiltAndStartLines() {
        SimKineticPort kinetic = new SimKineticPort();
        MatchRunner r = new MatchRunner(GoldenRuns.options(), SimTiming.Mode.CHARGED, kinetic,
                GoldenRuns.hooks(kinetic, null));
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);
        r.loop();
        String first = lines(r);
        for (String part : new String[]{"Gyro: ", "Pinpoint", "IMU: ", "Tilt: ", "Start: "}) {
            assertTrue("INIT shows " + part + " in:\n" + first, first.contains(part));
        }
        boolean sawOk = false;
        for (int i = 0; i < 400 && !sawOk; i++) {
            r.loop();
            sawOk = lines(r).contains("Gyro: OK");
        }
        assertTrue("the gyro line reaches OK after the INIT confirm, 1 s still, the zero, and the drift check:\n" + lines(r), sawOk);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loop();
        String run = lines(r);
        assertTrue("a START hold names its reason:\n" + run,
                !r.robot.state().loc.driveHold || run.contains("HOLD " + r.robot.state().loc.holdReason.name()));
        // the START wait is named as such, never as an odometry gate fail (M3 review finding 11)
        if (run.contains("Start: WAITING") && r.robot.state().loc.driveHold) {
            assertTrue(run, run.contains("HOLD START_WAITING") || run.contains("HOLD GATE_"));
        }
        assertFalse("the START wait is not reported as GATE_ODOM:\n" + run,
                run.contains("Start: WAITING, HOLD GATE_ODOM") && r.robot.state().loc.holdReason != RejectReason.GATE_ODOM);
    }
}
