package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.superstructure.TurretZero;
import org.junit.Before;
import org.junit.Test;

/** AUTO's turret zero reaches TeleOp through the carry the OpModes keep, or TeleOp re-homes. */
public class TurretHandoffTest {
    private static final int STOP_RAW = 700;
    private static final int END_RAW = 740;

    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private final TurretZero.Carry carry = new TurretZero.Carry();
    private double autoAngleRad;

    private Robot opMode(MatchInputs.Kind kind) {
        parts.script.match.opModeKind = kind;
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        Robot r = kind == MatchInputs.Kind.AUTO ? RobotFactory.auto(parts, clock, KineticPort.NONE, null)
                : RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        r.turretCarry(carry);
        return r;
    }

    private static TurretZero zero(Robot r) {
        return ((Superstructure) r.hooks().superstructure).zero;
    }

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    /** A whole AUTO whose turret homed on its stop and ended at {@link #END_RAW}. */
    @Before
    public void runAuto() {
        parts.script.turret.connected = true;
        parts.script.turret.rawCounts = STOP_RAW;
        Robot auto = opMode(MatchInputs.Kind.AUTO);
        loops(auto, 5);
        assertFalse("no zero, no hand-off", carry.valid);
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        zero(auto).setFromRehome(STOP_RAW);
        zero(auto).confirmByTags();
        parts.script.turret.rawCounts = END_RAW;
        loops(auto, 5);
        assertTrue(zero(auto).valid());
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(auto, 1);
        autoAngleRad = zero(auto).angleRad(END_RAW);
    }

    @Test
    public void teleOpKeepsTheAutoZeroWithoutHoming() {
        Robot tele = opMode(MatchInputs.Kind.TELEOP);
        loops(tele, 3);
        assertEquals(TurretZero.Source.HANDOFF, zero(tele).source());
        assertEquals(autoAngleRad, zero(tele).angleRad(END_RAW), 1e-9);
        assertTrue(tele.state().sup.turretZeroValid);
        assertTrue("a logged input, so a replay repeats it", tele.inputs().match.turretCarryValid);
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        loops(tele, 50);
        assertEquals("no re-home", TurretZero.Source.HANDOFF, zero(tele).source());
        assertEquals(0, tele.state().sup.rehomeTries);
        assertFalse("used up", carry.valid);
    }

    /** The way out of a wrong carried zero that refuses the confirm: STOP, then INIT, with no wait. */
    @Test
    public void stopInInitDropsTheCarrySoTheNextInitTakesAHandConfirm() {
        carry.offsetCounts -= 3000; // a belt slip: the carried zero is wrong
        Robot first = opMode(MatchInputs.Kind.TELEOP);
        loops(first, 3);
        assertEquals(TurretZero.Source.HANDOFF, zero(first).source());
        assertTrue(zero(first).confirmRefused(END_RAW));
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(first, 1);
        Robot again = opMode(MatchInputs.Kind.TELEOP);
        loops(again, 3);
        assertFalse(zero(again).valid());
        zero(again).confirmAtStop(END_RAW);
        assertEquals(TurretZero.Source.HAND_AT_STOP, zero(again).source());
    }

    @Test
    public void aStaleOrMovedOrMissingHandoffLeavesTheTurretToHome() {
        parts.script.turret.rawCounts = END_RAW + 500;
        Robot moved = opMode(MatchInputs.Kind.TELEOP);
        loops(moved, 3);
        assertFalse("moved", zero(moved).valid());

        parts.script.turret.rawCounts = 0;
        Robot reset = opMode(MatchInputs.Kind.TELEOP);
        loops(reset, 3);
        assertFalse("the encoder reset", zero(reset).valid());

        parts.script.turret.rawCounts = END_RAW;
        clock.advanceMs(31_000);
        Robot old = opMode(MatchInputs.Kind.TELEOP);
        loops(old, 3);
        assertFalse("too old", zero(old).valid());
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        loops(old, 1);

        Robot next = opMode(MatchInputs.Kind.TELEOP);
        loops(next, 3);
        assertFalse("used up", next.inputs().match.turretCarryValid);
        assertFalse(zero(next).valid());
    }
}
