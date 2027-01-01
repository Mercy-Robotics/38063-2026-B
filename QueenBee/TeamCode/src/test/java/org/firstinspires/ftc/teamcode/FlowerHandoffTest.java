package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.world.FlowerBelief;
import org.junit.Test;

/** What AUTO did at the FLOWERs reaches TeleOp as a logged input while it is fresh, and only once. */
public class FlowerHandoffTest {
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private final FlowerBelief.Carry carry = new FlowerBelief.Carry();

    private MatchInputs teleOp(int initLoops, boolean start) {
        parts.script.match.opModeKind = MatchInputs.Kind.TELEOP;
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        Robot r = RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        r.flowerCarry(carry);
        loops(r, initLoops);
        if (start) {
            parts.script.match.phase = MatchInputs.Phase.RUNNING;
            parts.script.match.started = true;
            loops(r, 2);
        }
        return r.inputs().match;
    }

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    private void autoEnded() {
        clock.advanceMs(20);
        carry.valid = true;
        carry.pulled = 0b0001;
        carry.left = 0b1110;
        carry.cellThirds = 18;
        carry.hiveSide = 0;
        carry.writtenNs = clock.nowNs();
    }

    private static void assertMasks(int pulled, int left, MatchInputs m) {
        assertEquals(pulled, m.flowersPulled);
        assertEquals(left, m.flowersLeft);
    }

    @Test
    public void aFreshCarryLastsThroughALongInitAndIsUsedUpAtStart() {
        autoEnded();
        MatchInputs m = teleOp(1600, true); // 32 s of INIT
        assertMasks(0b0001, 0b1110, m);
        assertEquals(18, m.cellThirds);
        assertEquals("the up CELL comes over, for a dead Limelight", 0, m.hiveSide);
        assertFalse("used up", carry.valid);
        assertMasks(0, 0, teleOp(2, false));
    }

    @Test
    public void aMissingOrOldCarryGivesNothing() {
        MatchInputs m = teleOp(2, false);
        assertMasks(0, 0, m);
        assertEquals(-1, m.cellThirds);
        assertEquals(-1, m.hiveSide);
        autoEnded();
        clock.advanceMs(31_000);
        assertMasks(0, 0, teleOp(2, true));
    }
}
