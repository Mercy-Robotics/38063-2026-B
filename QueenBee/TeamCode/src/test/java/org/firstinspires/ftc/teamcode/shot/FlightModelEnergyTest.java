package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1: with drag, the mechanical energy (0.5 |v|^2 + g_eff z per kg) falls on every step (Magnus does no
 * work); a spinning ball with CL = 0 flies exactly the drag-only path (to 1e-12).
 */
public class FlightModelEnergyTest {
    @Test
    public void dragRemovesEnergyEveryStep() {
        for (double clScale : new double[]{0.0, 1.0, -1.0}) {
            BallSpec b = ShotFixtures.pollen().withAero(0.5, clScale);
            FlightModel f = new FlightModel(b, AirSpec.seaLevel(), 0.005, 1000);
            f.setLaunch(0, 0, 0.45, 7.37 * Math.cos(0.91), 0.3, 7.37 * Math.sin(0.91), 0, -60, 2);
            double last = f.energyPerKg();
            int steps = 0;
            while (f.pz() >= 0 && steps < 400) {
                f.step();
                double e = f.energyPerKg();
                assertTrue("clScale " + clScale + " step " + steps + ": " + e + " >= " + last, e < last);
                last = e;
                steps++;
            }
            assertTrue(steps > 100);
        }
    }

    @Test
    public void zeroLiftWithSpinIsDragOnly() {
        BallSpec b = ShotFixtures.nectar().withAero(0.5, 0.0);
        FlightModel spin = new FlightModel(b, AirSpec.seaLevel(), 0.005, 1000);
        FlightModel none = new FlightModel(b, AirSpec.seaLevel(), 0.005, 1000);
        spin.setLaunch(0, 0, 0.45, 5, 1, 6, 30, -80, 10);
        none.setLaunch(0, 0, 0.45, 5, 1, 6, 0, 0, 0);
        for (int i = 0; i < 300; i++) {
            spin.step();
            none.step();
            assertEquals(none.px(), spin.px(), 1e-12);
            assertEquals(none.py(), spin.py(), 1e-12);
            assertEquals(none.pz(), spin.pz(), 1e-12);
            assertEquals(none.vz(), spin.vz(), 1e-12);
        }
    }
}
