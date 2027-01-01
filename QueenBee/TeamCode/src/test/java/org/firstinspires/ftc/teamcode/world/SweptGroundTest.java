package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.junit.Test;

/** With a dead webcam the shovel swings only over ground our own robot has just covered. */
public class SweptGroundTest {
    private final WorldTable w = new WorldTable();
    private final RobotState s = new RobotState();

    /** Drives straight along x from {@code from} to {@code to}, one pose each centimeter, half a second in all. */
    private void drive(double from, double to, double tS) {
        for (int i = 0; i <= 50; i++) {
            s.xM = from + (to - from) * i / 50.0;
            s.yM = 1.2;
            w.swept().cover(s.xM, s.yM, 0.0, tS + 0.01 * i);
        }
    }

    @Test
    public void aDeadWebcamNeedsOurOwnTrackAsProof() {
        drive(1.0, 1.0, 9.0);
        assertFalse("standing before ground it never covered", AutonomousTeleOp.sweepClear(s, w, false));
        assertTrue("only the staged balls can be there, and none is", AutonomousTeleOp.sweepClear(s, w, true));
        drive(1.0, 1.3, 10.0);
        assertFalse("up at the FLOWER: the spot ahead is still unproven", AutonomousTeleOp.sweepClear(s, w, false));
        drive(1.3, 1.1, 10.5);
        assertTrue("backed off over its own track", AutonomousTeleOp.sweepClear(s, w, false));
        drive(1.1, 1.1, 11.0 + SweptGround.FRESH_S);
        assertFalse("a ball may have rolled in since", AutonomousTeleOp.sweepClear(s, w, false));
    }

    @Test
    public void aRememberedBallStillBlocks() {
        drive(1.0, 1.3, 10.0);
        drive(1.3, 1.1, 10.5);
        w.ballCount = 1;
        w.ballX[0] = 1.1 + 0.3;
        w.ballY[0] = 1.2;
        assertFalse(AutonomousTeleOp.sweepClear(s, w, false));
        assertFalse(AutonomousTeleOp.sweepClear(s, w, true));
    }
}
