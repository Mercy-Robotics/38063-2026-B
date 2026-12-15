package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1: a drop with drag reaches the closed-form terminal speed {@code sqrt(2 m g_eff / (rho Cd A))} within 0.5%
 * after 10 s; 14.3 m/s for the planning POLLEN (SHOT-PHYSICS.md 4.2, buoyancy included in g).
 */
public class FlightModelTerminalTest {
    @Test
    public void dropsReachTerminalSpeed() {
        for (BallSpec b : new BallSpec[]{ShotFixtures.pollen(), ShotFixtures.nectar()}) {
            AirSpec air = AirSpec.seaLevel();
            FlightModel f = new FlightModel(b, air, 0.005, 2500);
            f.setStopBelowFloor(false);
            f.setRecordHistory(false);
            f.setLaunch(0, 0, 1000, 0, 0, 0, 0, 0, 0);
            while (f.t() < 10.0 - 1e-9) {
                f.step();
            }
            double speed = Math.sqrt(f.vx() * f.vx() + f.vy() * f.vy() + f.vz() * f.vz());
            double vt = Math.sqrt(2 * b.massKg * f.gEff() / (air.rhoKgM3 * b.cd * b.areaM2));
            assertEquals(vt, b.terminalSpeedMps(air), 1e-12);
            assertEquals(b.type + " terminal", vt, speed, 0.005 * vt);
            assertEquals(0.0, f.vx(), 0.0);
        }
        AirSpec air = AirSpec.seaLevel();
        assertEquals(14.3, ShotFixtures.pollen().terminalSpeedMps(air), 0.06);
        assertEquals(14.5, ShotFixtures.nectar().terminalSpeedMps(air), 0.06);
    }
}
