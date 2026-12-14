package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

/**
 * The MANUAL bulk cache, exactly (ARCHITECTURE.md 5.4; SIMULATORS.md 11.4 item 4): one clear per hub per loop
 * ({@code HubIO.beginLoop}); the first bulk-backed read after it makes one bulk read for that hub and every later read
 * that loop returns the same snapshot; a read with no clear returns last loop's values and costs nothing, so a missed
 * clear shows up as stale data in the sim too.
 */
public class ManualBulkCacheTest {
    private final SimWorld world = new SimWorld(new SimWorld.Options().seed(4).spread(false));
    private final SimTiming timing = new SimTiming(SimTiming.Mode.IDEAL, IoCostTable.load(), 4);
    private final SimParts parts = new SimParts(world, timing);
    private final TurretInputs turret = new TurretInputs();
    private final ShooterInputs shooter = new ShooterInputs();
    private final IntakeInputs intake = new IntakeInputs();
    private final WallSensorInputs walls = new WallSensorInputs();
    private final HubInputs hub = new HubInputs();

    private void beginLoop(long i) {
        parts.tx().beginLoop();
        timing.beginLoop(world.nowNs());
        parts.hub().beginLoop(i, world.nowS());
    }

    @Test
    public void oneBulkPerHubPerClearWhateverTheReaders() {
        beginLoop(0);
        parts.hub().updateInputs(hub);
        parts.turret().updateInputs(turret);
        parts.shooter().updateInputs(shooter);
        parts.intake().updateInputs(intake);
        parts.walls().updateInputs(walls);
        parts.turret().updateInputs(turret);
        assertEquals("CH and EH bulk, once each", 2, parts.tx().txOf(TxKind.BULK));
    }

    @Test
    public void aReadWithNoClearReturnsLastLoopsValuesForFree() {
        beginLoop(0);
        parts.turret().updateInputs(turret);
        parts.shooter().updateInputs(shooter);
        long turretBefore = turret.rawCounts;
        long wheelBefore = shooter.wheelCounts;

        world.turret.power.schedule(1.0, world.nowNs());    // the plant moves on
        world.flywheel.power.schedule(1.0, world.nowNs());
        world.advanceToNs(world.nowNs() + 300_000_000L);

        parts.tx().beginLoop();                             // a new loop with the clear missed
        parts.turret().updateInputs(turret);
        parts.shooter().updateInputs(shooter);
        assertEquals("stale CH value", turretBefore, turret.rawCounts);
        assertEquals("stale EH value", wheelBefore, shooter.wheelCounts);
        assertEquals("no bulk read without a clear", 0, parts.tx().txOf(TxKind.BULK));

        beginLoop(1);                                       // the clear: fresh values, one bulk per hub
        parts.turret().updateInputs(turret);
        parts.shooter().updateInputs(shooter);
        assertNotEquals("fresh CH value", turretBefore, turret.rawCounts);
        assertNotEquals("fresh EH value", wheelBefore, shooter.wheelCounts);
        assertEquals(2, parts.tx().txOf(TxKind.BULK));
    }

    @Test
    public void readsWithinOneLoopShareOneSnapshot() {
        beginLoop(0);
        parts.turret().updateInputs(turret);
        long first = turret.rawCounts;
        world.turret.power.schedule(1.0, world.nowNs());
        world.advanceToNs(world.nowNs() + 300_000_000L);
        parts.turret().updateInputs(turret);
        assertEquals("same snapshot within the loop", first, turret.rawCounts);
        assertEquals("one CH bulk", 1, parts.tx().txOf(TxKind.BULK));
    }
}
