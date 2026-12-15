package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 4.3: the pinned test shots (R = 3.556 m, the 4.3 height gain, POLLEN, sea level, Cd 0.50, no
 * lift, buoyancy on, h 0.5 ms; 52.1 deg at 7.37 m/s and 49 deg at 7.40 m/s) and the height change at the CELL range for
 * each change of the table, within 10% of each number. Near the minimum-speed angle the +/-1 deg values swing with a
 * 0.1 deg shift of the optimum, so at 52.1 deg they are pinned only as "both negative, each under 5 mm".
 */
public class FlightModelSensitivityTest {
    private static final double R = 3.556;
    private static final double H = 0.0005;

    private static double height(BallSpec b, double deg, double v, double cl, boolean buoyancy) {
        FlightModel f = new FlightModel(b, AirSpec.seaLevel(), H, 5000);
        f.setBuoyancy(buoyancy);
        f.setStopBelowFloor(false);
        double a = Math.toRadians(deg);
        double vx = v * Math.cos(a);
        double vz = v * Math.sin(a);
        if (cl != 0.0) {
            f.setConstantCl(cl);
        }
        f.setLaunch(0, 0, 0, vx, 0, vz, 0, cl != 0.0 ? -10.0 : 0.0, 0);
        Crossing c = new Crossing();
        assertTrue(f.runToPlane(R, 0, 0, -1, 0, 0, 3.0, c));
        return c.z;
    }

    private static BallSpec ball() {
        return new BallSpec(org.firstinspires.ftc.teamcode.game.BallType.POLLEN, 0.07112, 0.025, 0.635, 0.5, 0.0, 0.0,
                0.0, 0.0);
    }

    private static void within10(String what, double wantCm, double gotM) {
        assertEquals(what, wantCm, gotM * 100, Math.abs(wantCm) * 0.10);
    }

    @Test
    public void designShotAt52Deg() {
        BallSpec b = ball();
        double z0 = height(b, 52.1, 7.37, 0, true);
        assertTrue("the pinned shot reaches the aim height: " + z0, z0 > 1.05 && z0 < 1.08);
        within10("+1% speed", 6.75, height(b, 52.1, 7.37 * 1.01, 0, true) - z0);
        within10("Cd 0.50 to 0.40", 10.9, height(b.withAero(0.4, 0), 52.1, 7.37, 0, true) - z0);
        within10("CL 0 to +0.05", 1.63, height(b, 52.1, 7.37, 0.05, true) - z0);
        double up = height(b, 53.1, 7.37, 0, true) - z0;
        double down = height(b, 51.1, 7.37, 0, true) - z0;
        assertTrue("+1 deg " + up, up < 0 && up > -0.005);
        assertTrue("-1 deg " + down, down < 0 && down > -0.005);
        double noBuoy = height(b, 52.1, 7.37, 0, false) - z0;
        assertTrue("buoyancy left out: about -3 cm, got " + noBuoy * 100, noBuoy < -0.025 && noBuoy > -0.035);
    }

    @Test
    public void specShotAt49Deg() {
        BallSpec b = ball();
        double z0 = height(b, 49, 7.40, 0, true);
        assertTrue("the 49 deg shot reaches the aim height: " + z0, z0 > 1.04 && z0 < 1.09);
        within10("+1% speed", 5.85, height(b, 49, 7.40 * 1.01, 0, true) - z0);
        within10("+1 deg", 1.47, height(b, 50, 7.40, 0, true) - z0);
        within10("-1 deg", -1.88, height(b, 48, 7.40, 0, true) - z0);
        within10("Cd 0.50 to 0.40", 9.07, height(b.withAero(0.4, 0), 49, 7.40, 0, true) - z0);
        within10("CL 0 to +0.05", 2.14, height(b, 49, 7.40, 0.05, true) - z0);
    }
}
