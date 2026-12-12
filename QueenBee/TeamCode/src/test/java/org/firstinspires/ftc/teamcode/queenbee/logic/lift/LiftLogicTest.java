package org.firstinspires.ftc.teamcode.queenbee.logic.lift;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Lift;
import org.junit.Test;

/** Lift requests: raise only when still; lower with the shed check, or blind (with a warning) when the webcam is not healthy. */
public class LiftLogicTest {
    private static LiftLogic raised() {
        LiftLogic l = new LiftLogic();
        l.zeroHere(0.0);
        l.request(LiftLogic.Request.RAISE, 0.0, true, true, 0.0);
        assertEquals(Lift.UP_MM, l.targetMm(), 1e-9);
        return l;
    }

    @Test
    public void raiseOnlyWhenStill() {
        LiftLogic l = new LiftLogic();
        l.zeroHere(0.0);
        l.request(LiftLogic.Request.RAISE, 1.0, true, true, 0.0);
        assertEquals(Lift.DOWN_MM, l.targetMm(), 1e-9);
    }

    @Test
    public void lowerWaitsForClearShedsWhenTheWebcamWorks() {
        LiftLogic l = raised();
        l.request(LiftLogic.Request.LOWER, 1.0, true, false, 1.0);
        assertEquals(Lift.UP_MM, l.targetMm(), 1e-9);
        l.request(LiftLogic.Request.LOWER, 1.0, true, true, 1.1);
        assertEquals(Lift.DOWN_MM, l.targetMm(), 1e-9);
        assertFalse(l.loweredBlind());
    }

    @Test
    public void lowerGoesAheadBlindWithAWarningWhenTheWebcamIsDown() {
        LiftLogic l = raised();
        l.request(LiftLogic.Request.LOWER, 1.0, false, false, 1.0);
        assertEquals(Lift.DOWN_MM, l.targetMm(), 1e-9);
        assertTrue(l.loweredBlind());
    }

    @Test
    public void forcedLowerAlwaysLowers() {
        LiftLogic l = raised();
        l.request(LiftLogic.Request.LOWER_FORCED, 1.0, true, false, 1.0);
        assertEquals(Lift.DOWN_MM, l.targetMm(), 1e-9);
        assertFalse(l.loweredBlind());
    }
}
