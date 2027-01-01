package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

/** The sim's devices answer as the mounted parts do, so the shipped robot values are what the sim tests. */
public class SimDeviceTest {
    @Test
    public void theShippedWallGainReadsTheSimsLaser() {
        double gain = QbTuning.Loc.WALL_GAIN[WallSensorInputs.LEFT];
        assertEquals("0.5 m", 500.0, gain * SimBus.WallVolts.of(0.5), 0.1);
        assertEquals("past its range it reads full scale", 1000.0, gain * SimBus.WallVolts.of(2.0), 0.1);
        assertEquals("a dropout", 0.0, SimBus.WallVolts.of(Double.NaN), 0.0);
    }

    @Test
    public void theHubFlagsTheCurrentTheRobotAskedFor() {
        SimWorld world = new SimWorld(new SimWorld.Options().seed(4).spread(false));
        SimParts parts = new SimParts(world, new SimTiming(SimTiming.Mode.IDEAL, IoCostTable.load(), 4));
        for (int loop = 0; loop < 8; loop++) {          // INIT: one queued write per loop
            parts.slowWrites().beginLoop();
            parts.slowWrites().runOne();
        }
        // each at about 7 A: over the robot's 6 A
        world.intake.power.value = 1.0;
        world.intake.loadFrac = 0.73;
        world.indexer.power.value = 1.0;
        world.indexer.loadFrac = 0.73;
        for (int ms = 0; ms < 1000; ms++) {
            world.intake.step(12.0, 0.001);
            world.indexer.step(12.0, 0.001);
        }
        world.flywheel.power.value = Math.sqrt(7.0 / FlywheelPlant.STALL_CURRENT_A);
        world.flywheel.step(12.0, 1e-6);
        world.lift.power.value = Math.sqrt(7.0 / LiftPlant.STALL_CURRENT_A);
        world.lift.step(12.0, 1e-6);
        assertTrue("intake " + world.intake.currentA, world.intake.overCurrent);
        assertTrue("indexer " + world.indexer.currentA, world.indexer.overCurrent);
        assertTrue("flywheel " + world.flywheel.currentA, world.flywheel.overCurrent);
        assertTrue("lift " + world.lift.currentA, world.lift.overCurrent);
    }
}
