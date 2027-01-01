package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/** The default world draws tires, power, and turret per seed, wide enough to be worse than the robot plans for. */
public class SimRealismTest {
    private static final int SEEDS = 40;
    /** What the robot plans for ({@code AccelCaps.TRACTION_MU}), as a number of its own. */
    private static final double PLANNED_MU = 0.8;
    private static final double[] FORWARD = {1, 1, 1, 1};
    private static final double[] LEFT = {-1, 1, 1, -1};

    private static SimWorld world(long seed) {
        return new SimWorld(new SimWorld.Options().seed(seed).start(1.8, 1.8, 0.0));
    }

    private static void drive(SimWorld w, double[] p) {
        for (int i = 0; i < 4; i++) {
            w.drive.power[i].schedule(p[i], w.nowNs());
        }
    }

    private static void step(SimWorld w) {
        w.advanceToNs(w.nowNs() + SimWorld.STEP_NS);
    }

    @Test
    public void gripCanBeBelowWhatTheRobotPlansFor() {
        double min = 9;
        double max = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            SimWorld w = world(seed);
            drive(w, FORWARD);
            step(w);
            double n = 0;
            for (double f : w.drive.wheelForceN) {
                n += f;
            }
            double grip = n / (w.drive.massKg * DrivePlant.G);
            min = Math.min(min, grip);
            max = Math.max(max, grip);
        }
        assertTrue("least grip " + min, min < PLANNED_MU - 0.05);
        assertTrue("most grip " + max, max > 0.95);
    }

    @Test
    public void strafingIsSlowerThanDrivingForward() {
        double worst = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            SimWorld f = world(seed);
            drive(f, FORWARD);
            f.advanceToNs(2_000_000_000L);
            SimWorld l = world(seed);
            drive(l, LEFT);
            l.advanceToNs(2_000_000_000L);
            worst = Math.max(worst, Math.abs(l.chassis.vLeftMps() / f.chassis.vForwardMps()));
        }
        assertTrue("fastest strafe over forward " + worst, worst < 0.97);
    }

    @Test
    public void wheelsCarryUnequalLoad() {
        for (long seed = 1; seed <= SEEDS; seed++) {
            SimWorld w = world(seed);
            drive(w, FORWARD);
            step(w);
            double min = 1e9;
            double max = 0;
            for (double f : w.drive.wheelForceN) {
                min = Math.min(min, f);
                max = Math.max(max, f);
            }
            assertTrue("seed " + seed + " wheel forces " + min + " to " + max, max - min > 0.005 * max);
        }
    }

    @Test
    public void equalPowerDoesNotDriveStraight() {
        double worst = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            SimWorld w = world(seed);
            drive(w, FORWARD);
            w.advanceToNs(2_000_000_000L);
            worst = Math.max(worst, Math.abs(w.chassis.headingRad));
        }
        assertTrue("largest heading drift in 2 s, rad: " + worst, worst > 0.05);
    }

    @Test
    public void servosLoadTheBattery() {
        SimWorld still = world(1);
        SimWorld turning = world(1);
        turning.turret.power.schedule(1.0, 0L);
        still.advanceToNs(100_000_000L);
        turning.advanceToNs(100_000_000L);
        assertTrue("volts still " + still.battery.volts + ", turret turning " + turning.battery.volts,
                turning.battery.volts < still.battery.volts - 0.01);
    }

    /** Wheels held (a wall) at full power. */
    private static SimWorld stalled(long seed, double seconds) {
        SimWorld w = world(seed);
        w.hand(0, 0, 0, seconds, false);
        drive(w, FORWARD);
        return w;
    }

    @Test
    public void aWeakBatteryBrownsOutAndTheMotorsStop() {
        int browned = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            // Full reverse out of full speed, the hardest thing a driver does to the battery.
            SimWorld w = world(seed);
            drive(w, FORWARD);
            w.advanceToNs(700_000_000L);
            drive(w, new double[] {-1, -1, -1, -1});
            boolean low = false;
            for (int i = 0; i < 100; i++) {
                step(w);
                if (low && w.drive.wheelForceN[0] == 0.0) {
                    browned++;
                    break;
                }
                low |= w.battery.volts < 7.0;
            }
        }
        assertTrue("seeds that browned out: " + browned, browned > 0);
    }

    @Test
    public void aLongStallBlowsTheMainFuse() {
        int blown = 0;
        for (long seed = 1; seed <= SEEDS && blown == 0; seed++) {
            SimWorld w = stalled(seed, 30.0);
            w.advanceToNs(30_000_000_000L);
            blown += w.battery.volts == 0.0 ? 1 : 0;
        }
        assertTrue("seeds that blew the fuse: " + blown, blown > 0);
    }

    /** Turret speed (rad/s) after 0.25 s at {@code power}, from the ZERO stop. */
    private static double turretRate(SimWorld w, double power) {
        w.turret.placeAt(QbConfig.Turret.ZERO_STOP_RAD);
        w.turret.power.schedule(power, w.nowNs());
        w.advanceToNs(w.nowNs() + 250_000_000L);
        return w.turret.rateRadPerS;
    }

    @Test
    public void theTurretCanRunFasterThanTheRobotsTopSpeed() {
        double max = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            max = Math.max(max, Math.toDegrees(turretRate(world(seed), 1.0)));
        }
        assertTrue("fastest turret, deg/s: " + max, max > 360.0);
    }

    @Test
    public void theTwoTurretServosDiffer() {
        double min = 9;
        double max = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            double slow = turretRate(world(seed), 0.12) / turretRate(world(seed), 1.0);
            min = Math.min(min, slow);
            max = Math.max(max, slow);
        }
        // One shared dead band would give every seed the same ratio.
        assertTrue("slow over fast speed from " + min + " to " + max, max - min > 0.01);
    }

    @Test
    public void theEncoderRateShowsTheGearPlay() {
        SimWorld w = world(1);
        turretRate(w, 1.0);
        w.turret.power.schedule(-1.0, w.nowNs());
        int inPlay = 0;
        for (int i = 0; i < 100; i++) {
            step(w);
            inPlay += w.turret.rateRadPerS < 0 && w.turret.rawCountsPerS == 0.0 ? 1 : 0;
        }
        assertTrue("steps with the ring turning back and the encoder still: " + inPlay, inPlay > 0);
    }
}
