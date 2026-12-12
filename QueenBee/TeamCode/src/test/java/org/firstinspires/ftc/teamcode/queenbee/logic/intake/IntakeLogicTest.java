package org.firstinspires.ftc.teamcode.queenbee.logic.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Intake;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.BallCounter;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.IndexerLogic;
import org.junit.Test;

/** Intake stops at 4 (G407), the NNN pulse skip, the FLOWER hand-back, the webcam guard, and the S1 reject (G408). */
public class IntakeLogicTest {
    private static IntakeLogic.Inputs want() {
        IntakeLogic.Inputs in = new IntakeLogic.Inputs();
        in.wantIntake = true;
        return in;
    }

    @Test
    public void intakesUntilFourThenPulsesAndCloses() {
        BallCounter c = new BallCounter();
        c.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        IntakeLogic l = new IntakeLogic(c);
        l.update(want(), 0.0);
        assertEquals(IntakeLogic.State.INTAKING, l.state());
        assertEquals(VisorHeight.OPEN, l.visor());
        assertEquals(IndexerLogic.IntakeRequest.FORWARD, l.indexerRequest());

        c.onS1Entry(BallType.POLLEN, true, false, 0.05);
        l.update(want(), 0.06);
        assertEquals(IntakeLogic.State.FULL_PULSE, l.state());
        assertTrue(l.rollerPower() < 0.0);

        double t = 0.06;
        while (t < 2.0 && l.state() != IntakeLogic.State.FULL) {
            t += 0.01;
            l.update(want(), t);
        }
        assertEquals(IntakeLogic.State.FULL, l.state());
        assertEquals(VisorHeight.CLOSED, l.visor());
        assertEquals(0.0, l.rollerPower(), 1e-9);
        // RB still held: stays FULL, the roller does not run forward.
        l.update(want(), t + 0.5);
        assertEquals(IntakeLogic.State.FULL, l.state());
        assertTrue(l.rollerPower() <= Intake.HOLD_POWER);
    }

    @Test
    public void threeNectarFirstSkipsThePulse() {
        BallCounter c = new BallCounter();
        c.seed(BallType.OWN_NECTAR, BallType.OWN_NECTAR, BallType.OWN_NECTAR);
        IntakeLogic l = new IntakeLogic(c);
        l.update(want(), 0.0);
        c.onS1Entry(BallType.POLLEN, true, false, 0.05);
        IntakeLogic.Inputs justPicked = want();
        justPicked.sinceLastPickupSec = 0.01;  // the 4th ball just entered: the visor waits before closing
        l.update(justPicked, 0.06);
        assertEquals(IntakeLogic.State.FULL_CLOSING, l.state());
        assertEquals(Intake.HOLD_POWER, l.rollerPower(), 1e-9);  // no reverse pulse: a light hold
        l.update(want(), 0.4);
        assertEquals(IntakeLogic.State.FULL, l.state());
        assertEquals(VisorHeight.CLOSED, l.visor());
    }

    @Test
    public void leavingTheFlowerToolAtFourSkipsThePulse() {
        BallCounter c = new BallCounter();
        c.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        IntakeLogic l = new IntakeLogic(c);
        IntakeLogic.Inputs in = new IntakeLogic.Inputs();
        in.flowerToolActive = true;
        in.flowerVisor = VisorHeight.FLOWER;
        l.update(in, 0.0);
        assertEquals(IntakeLogic.State.FLOWER_TOOL, l.state());
        assertEquals(VisorHeight.FLOWER, l.visor());
        l.update(new IntakeLogic.Inputs(), 0.1);
        assertEquals(IntakeLogic.State.FULL, l.state());
    }

    @Test
    public void webcamGuardClosesTheVisorEvenWithIntakeHeld() {
        IntakeLogic l = new IntakeLogic(new BallCounter());
        IntakeLogic.Inputs in = want();
        in.webcamOpponentNear = true;
        l.update(in, 0.0);
        assertEquals(IntakeLogic.State.WEBCAM_GUARD, l.state());
        assertEquals(VisorHeight.CLOSED, l.visor());
    }

    @Test
    public void s1RejectReversesForItsFullTime() {
        IntakeLogic l = new IntakeLogic(new BallCounter());
        IntakeLogic.Inputs in = want();
        in.rejectNow = true;
        l.update(in, 0.0);
        assertEquals(IntakeLogic.State.REJECT, l.state());
        assertTrue(l.rejectedThisLoop());
        assertTrue(l.reversing());
        l.update(want(), Intake.REJECT_SEC / 2);
        assertEquals(IntakeLogic.State.REJECT, l.state());
        l.update(want(), Intake.REJECT_SEC + 0.01);
        assertEquals(IntakeLogic.State.INTAKING, l.state());
    }

    @Test
    public void purgeRunsTheRollerWithTheVisorClosed() {
        BallCounter c = new BallCounter();
        c.seed(BallType.POLLEN);
        IntakeLogic l = new IntakeLogic(c);
        IntakeLogic.Inputs in = new IntakeLogic.Inputs();
        in.purging = true;
        l.update(in, 0.0);
        assertEquals(IntakeLogic.State.PURGE, l.state());
        assertEquals(VisorHeight.CLOSED, l.visor());
        assertEquals(Intake.ROLLER_POWER, l.rollerPower(), 1e-9);
        in.purging = false;
        l.update(in, 1.0);
        assertEquals(IntakeLogic.State.IDLE, l.state());
        assertEquals(0.0, l.rollerPower(), 1e-9);
    }
}
