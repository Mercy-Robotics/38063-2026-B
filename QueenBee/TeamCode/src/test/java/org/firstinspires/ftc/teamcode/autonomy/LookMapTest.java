package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** The heading that shows what the webcam has not seen. */
public class LookMapTest {
    @Test
    public void itTurnsToTheSideItHasNotSeenAndToAFreshSpill() {
        LookMap looks = new LookMap();
        // from the middle of the audience half: everything but the side toward +x has just been seen
        for (int k = 1; k < LookMap.HEADINGS; k++) {
            looks.see(1.8, 1.0, k * 2.0 * Math.PI / LookMap.HEADINGS, 100.0);
        }
        assertEquals(0.0, looks.heading(1.8, 1.0, Math.PI / 2.0, 100.0), 1e-9);
        looks.see(1.8, 1.0, 0.0, 100.0);
        looks.spill(0.6, 1.0, 0.6);
        assertEquals(Math.PI, Math.abs(looks.heading(1.8, 1.0, Math.PI / 2.0, 100.0)), 1e-9);
    }
}
