package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/**
 * PORT-MAP.md F19 {@code FieldCentricHeadingTest} (M5 review major 8): field-centric sticks start in the alliance's
 * driver frame (stick forward drives away from our driver wall on both alliances), they turn with the driver's heading
 * view ({@code RobotState.driverHeadingRad}), and a vision correction of the fused heading never rotates them. Also the
 * review's blocker 1 at the source: the INIT count entry never goes out after START.
 */
public class FieldCentricHeadingTest {
    private static final double TOL = 1e-6;

    /** Robot-frame (forward, left) of the last loop's wheel powers ({@code MecanumMath.wheels} inverted). */
    private static double[] robotPush(TeleOpRig r) {
        double fl = r.drive.power(DriveOutputs.FL);
        double bl = r.drive.power(DriveOutputs.BL);
        double fr = r.drive.power(DriveOutputs.FR);
        double br = r.drive.power(DriveOutputs.BR);
        return new double[]{(fl + bl + fr + br) / 4.0, (-fl + bl + fr - br) / 4.0};
    }

    private static TeleOpRig playing(Alliance a, double fieldHeading) {
        TeleOpRig r = new TeleOpRig();
        r.in.match.alliance = a;
        r.pose(1.8288, 1.8288, fieldHeading);
        r.s.driverHeadingRad = fieldHeading;
        r.step();
        r.play();
        r.step();
        return r;
    }

    /** The field heading that points away from the alliance's driver wall. */
    private static double away(Alliance a) {
        return TeleOpDrive.startFrameOffsetRad(a);
    }

    @Test
    public void stickForwardDrivesAwayFromOurDriversOnBothAlliances() {
        for (Alliance a : new Alliance[]{Alliance.RED, Alliance.BLUE}) {
            // the robot faces away from our drivers: stick forward is robot forward
            TeleOpRig r = playing(a, away(a));
            r.sticks(0.6, 0.0, 0.0);
            r.run(0.5);
            double[] p = robotPush(r);
            assertTrue(a + ": forward " + p[0], p[0] > 0.1);
            assertEquals(a + ": no strafe", 0.0, p[1], 0.02);
            // the robot faces our drivers: stick forward is robot backward
            r = playing(a, away(a) + Math.PI);
            r.sticks(0.6, 0.0, 0.0);
            r.run(0.5);
            p = robotPush(r);
            assertTrue(a + ": backward " + p[0], p[0] < -0.1);
        }
    }

    @Test
    public void aVisionCorrectionOfTheFusedHeadingDoesNotRotateTheSticks() {
        TeleOpRig a = playing(Alliance.RED, 0.0);
        TeleOpRig b = playing(Alliance.RED, 0.0);
        // the fused heading jumps by a tag correction; the driver's view does not move
        b.s.headingRad = 0.3;
        b.s.driverHeadingRad = 0.0;
        a.sticks(0.5, 0.2, 0.0);
        b.sticks(0.5, 0.2, 0.0);
        a.run(0.5);
        b.run(0.5);
        for (int w = 0; w < DriveOutputs.WHEELS; w++) {
            assertEquals("wheel " + w, a.drive.power(w), b.drive.power(w), TOL);
        }
    }

    @Test
    public void theCountEntryNeverGoesOutAfterStart() {
        TeleOpRig r = new TeleOpRig().play();
        for (int i = 0; i < 10; i++) {
            assertEquals(Requests.NO_COUNT_ENTRY, r.step().countEntry);
        }
    }
}
