package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Escapement;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/** Rule 20: soft limits on the hood, escapement, FLOWER swing, FLOWER bolt, and gate. A bad tune can never reach a hard stop. */
public class SoftLimitsTest {

    @Test
    public void escapementAnglesStayHalfADegreeInsideTheStops() {
        assertEquals(0.5, SoftLimits.escapementDeg(-3.0), 1e-9);
        assertEquals(12.31, SoftLimits.escapementDeg(20.0), 1e-9);
        assertEquals("NaN opens (the rest), never a stop", 0.5, SoftLimits.escapementDeg(Double.NaN), 1e-9);
        assertEquals(0.0, SoftLimits.ESCAPEMENT_OPEN_STOP_DEG, 0.0);
        assertEquals(12.81, SoftLimits.ESCAPEMENT_CLAMPED_STOP_DEG, 0.0);
        // The CAD commands (0.5 deg inside each stop) pass the clamp unchanged.
        assertEquals(0.5, SoftLimits.escapementDeg(0.5), 1e-9);
        assertEquals(12.3, SoftLimits.escapementDeg(Escapement.CLAMPED_DEG), 1e-9);
    }
}
