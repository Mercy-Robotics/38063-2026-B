package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 6: with no air (Cd = CL = 0, no buoyancy) the RK4 flight matches the parabola
 * {@code z(x) = x tan a - g x^2 / (2 v^2 cos^2 a)} within 0.01 mm over 4 m, at the check's 5 ms step, through the Hermite
 * plane crossing.
 */
public class FlightModelNoAirTest {
    private static final double G = AirSpec.G_STANDARD;

    @Test
    public void vacuumFlightIsTheParabola() {
        BallSpec ball = ShotFixtures.pollen().withAero(0.0, 0.0);
        AirSpec vacuum = new AirSpec(0.0, G);
        FlightModel f = new FlightModel(ball, vacuum, ShotFixtures.CHECK_STEP_S, 2000);
        f.setStopBelowFloor(false);
        Crossing c = new Crossing();
        double worst = 0.0;
        int n = 0;
        for (double deg = 20; deg <= 80; deg += 7.5) {
            double a = Math.toRadians(deg);
            for (double v = 6.5; v <= 11.0; v += 1.5) {
                for (double x = 0.25; x <= 4.0; x += 0.25) {
                    f.setLaunch(0, 0, 0, v * Math.cos(a), 0, v * Math.sin(a), 0, -50, 0);
                    assertTrue(f.runToPlane(x, 0, 0, -1, 0, 0, 10.0, c));
                    double cos = Math.cos(a);
                    double want = x * Math.tan(a) - G * x * x / (2 * v * v * cos * cos);
                    worst = Math.max(worst, Math.abs(c.z - want));
                    assertEquals(x, c.x, 1e-9);
                    assertEquals(x / (v * cos), c.tS, 1e-9);
                    n++;
                }
            }
        }
        assertTrue(n > 300);
        assertTrue("worst " + worst * 1000 + " mm", worst <= 1e-5);
    }

    @Test
    public void gravityLessBuoyancyIsUsedWithAir() {
        BallSpec b = ShotFixtures.pollen();
        AirSpec air = AirSpec.seaLevel();
        FlightModel f = new FlightModel(b, air, 0.005);
        assertEquals(G * (1 - air.rhoKgM3 * b.volumeM3 / b.massKg), f.gEff(), 1e-12);
        // buoyancy is about 0.91% of POLLEN's weight (SHOT-PHYSICS.md 4.2)
        assertEquals(0.0091, 1 - f.gEff() / G, 0.0002);
        f.setBuoyancy(false);
        assertEquals(G, f.gEff(), 0.0);
        assertEquals(101325.0 / (287.05 * 293.15), air.rhoKgM3, 1e-12);
    }
}
