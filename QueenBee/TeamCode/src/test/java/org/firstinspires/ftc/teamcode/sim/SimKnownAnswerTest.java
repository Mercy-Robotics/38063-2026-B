package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * Known answers for the simple plants (M1-PLAN.md 5.4, TEST-PLAN.md 6.3), with the spread off: the drive's free speed
 * and its first push against the traction cap, the flywheel's spin-up to its free speed, and energy that never rises
 * with no input (BRAKE and FLOAT), and where the wall rays start to see the top rail.
 */
public class SimKnownAnswerTest {
    private static SimWorld world() {
        return new SimWorld(new SimWorld.Options().seed(1).spread(false).start(1.8, 1.8, 0.0));
    }

    private static void allDrive(SimWorld w, double p) {
        for (int i = 0; i < 4; i++) {
            w.drive.power[i].schedule(p, w.nowNs());
        }
    }

    @Test
    public void wallRaysSeeTheRailOnlyPastTheConeReach() {
        double z = QbConfig.WallSensors.FRONT_LENS_Z_M;
        double band = FieldConfig.FIELD_WALL_TOP_M - WallRays.RAIL_BAND_M;
        // Known answer: a lens 0.1 m under the band reaches it 0.1 / tan 12.5 deg out (the 25 deg cone), by hand.
        assertEquals("reach 0.1 m under the band", 0.45107085036620576, WallRays.railFrom(band - 0.1), 1e-12);
        assertEquals("a lens at the band sees it at once", 0.0, WallRays.railFrom(band), 0.0);
        assertEquals("a lens over the band sees it at once", 0.0, WallRays.railFrom(band + 0.05), 0.0);
        assertTrue("a lower lens reaches it farther out",
                WallRays.railFrom(QbConfig.WallSensors.REAR_LENS_Z_M) >= WallRays.railFrom(z));
        // Head-on, the nearest hit is the panel or the rail face, whichever is nearer once the rail is in reach.
        SimWorld w = world();
        double panel = FieldConfig.FIELD_SIZE_M - (1.8 + QbConfig.WallSensors.FRONT_LENS_X_M);
        double rail = panel - FieldConfig.FIELD_RAIL_INSET_M;
        double expected = rail >= WallRays.railFrom(z) ? Math.min(panel, rail) : panel;
        assertEquals("front range (m)", expected, w.walls.nearest(w.chassis, WallRays.FRONT), 1e-9);
    }

    @Test
    public void driveReachesItsFreeSpeedLessRollingDrag() {
        SimWorld w = world();
        allDrive(w, 1.0);
        w.advanceToNs(3_000_000_000L);
        DrivePlant d = w.drive;
        double drag = DrivePlant.ROLLING_DRAG_G * d.massKg * DrivePlant.G;
        double expected = d.freeTreadMps
                * (w.battery.volts / DrivePlant.V_NOMINAL - drag * d.wheelRadiusM / (4.0 * DrivePlant.STALL_TORQUE_NM));
        assertEquals("free speed (m/s)", expected, w.chassis.vForwardMps(), expected * 0.01);
        assertEquals("straight", 0.0, w.chassis.vLeftMps(), 1e-6);
        assertEquals("no turn", 0.0, w.chassis.omegaRadPerS, 1e-6);
    }

    @Test
    public void firstPushIsTheStallForceOrTheTractionCap() {
        SimWorld w = world();
        allDrive(w, 1.0);
        DrivePlant d = w.drive;
        double volts = w.battery.volts;
        w.advanceToNs(SimWorld.STEP_NS);
        double push = DrivePlant.STALL_TORQUE_NM * (volts / DrivePlant.V_NOMINAL) / d.wheelRadiusM;
        double cap = DrivePlant.MU * d.massKg * DrivePlant.G / 4.0;
        boolean capped = push * Math.sqrt(2.0) > cap;
        double perWheel = capped ? cap / Math.sqrt(2.0) : push;
        assertEquals("capped flag", capped, d.wheelCapped[0]);
        assertEquals("first acceleration (m/s^2)", 4.0 * perWheel / d.massKg, w.chassis.axMps2, 1e-9);
    }

    @Test
    public void flywheelSpinsUpToItsFreeSpeedLessFriction() {
        SimWorld w = world();
        w.flywheel.power.schedule(1.0, 0L);
        double last = 0.0;
        for (int i = 1; i <= 80; i++) {
            w.advanceToNs(i * 50_000_000L);
            assertTrue("spin-up never falls back", w.flywheel.motorRadPerS >= last - 1e-9);
            last = w.flywheel.motorRadPerS;
        }
        double stall = FlywheelPlant.STALL_TORQUE_NM;
        double free = w.flywheel.freeRadPerS;
        double d = w.battery.volts / DrivePlant.V_NOMINAL;
        double expected = (stall * d - FlywheelPlant.COULOMB_NM) / (stall / free + FlywheelPlant.VISCOUS_NM_PER_RAD_S);
        assertEquals("flywheel motor free speed (rad/s)", expected, w.flywheel.motorRadPerS, expected * 0.005);
    }

    @Test
    public void energyNeverRisesWithNoInput() {
        for (int brake = 0; brake <= 1; brake++) {
            SimWorld w = world();
            w.drive.brake.schedule(brake, 0L);
            w.chassis.vxMps = 1.0;
            w.chassis.vyMps = -0.4;
            w.chassis.omegaRadPerS = 1.5;
            DrivePlant d = w.drive;
            double e = w.chassis.kineticEnergyJ(d.massKg, d.yawInertiaKgM2);
            for (int i = 1; i <= 5000; i++) {
                w.advanceToNs(i * SimWorld.STEP_NS);
                double now = w.chassis.kineticEnergyJ(d.massKg, d.yawInertiaKgM2);
                assertTrue((brake == 1 ? "BRAKE" : "FLOAT") + " step " + i + ": energy rose " + e + " -> " + now,
                        now <= e + 1e-9);
                e = now;
            }
            assertTrue("it stops", e < 0.05);
        }
    }
}
