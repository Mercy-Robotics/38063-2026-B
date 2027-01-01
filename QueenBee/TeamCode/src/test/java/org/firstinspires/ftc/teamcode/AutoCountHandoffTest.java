package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.world.FlowerBelief;
import org.junit.Test;

/** The balls AUTO left aboard reach TeleOp; an unknown count is cleared by holding COLLECT, with the intake off. */
public class AutoCountHandoffTest {
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private final FlowerBelief.Carry carry = new FlowerBelief.Carry();

    private Robot opMode(MatchInputs.Kind kind) {
        parts.script.match.opModeKind = kind;
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        parts.script.indexer.connected = true;
        parts.script.intake.connected = true;
        parts.script.hub.ehLink = HubInputs.Link.LINK_OK;
        parts.script.hub.ehBulkOk = true;
        parts.script.hub.batteryV = 12.5;
        Robot r = kind == MatchInputs.Kind.AUTO ? RobotFactory.auto(parts, clock, KineticPort.NONE, null)
                : RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        r.flowerCarry(carry);
        loops(r, 5);
        return r;
    }

    private void start(Robot r) {
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        loops(r, 3);
    }

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    private void autoEndsWithOneBall() {
        autoEndsWith(1);
    }

    private void autoEndsWith(int balls) {
        Robot auto = opMode(MatchInputs.Kind.AUTO);
        start(auto);
        auto.state().sup.queue.clear();
        auto.state().sup.heldCount = balls; // it shot the rest of its four
        loops(auto, 2);
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(auto, 1);
    }

    @Test
    public void teleOpKnowsWhatAutoLeftWithNoDriverEntry() {
        autoEndsWithOneBall();
        Robot tele = opMode(MatchInputs.Kind.TELEOP);
        start(tele);
        assertTrue(tele.state().sup.countKnown);
        assertEquals(1, tele.state().sup.heldCount);
    }

    @Test
    public void anEmptyRobotFromAutoDoesNotVouchForTheRightPocket() {
        autoEndsWith(0);
        Robot tele = opMode(MatchInputs.Kind.TELEOP);
        start(tele);
        assertEquals(0, tele.state().sup.heldCount);
        assertEquals(SuperState.Pocket.UNKNOWN, tele.state().sup.pocketRight);
    }

    @Test
    public void theDriversEntryWinsAndStartsFromTheCarried() {
        autoEndsWithOneBall();
        Robot tele = opMode(MatchInputs.Kind.TELEOP);
        parts.script.gamepad.buttons[0] = GamepadInputs.DPAD_UP;
        loops(tele, 1);
        parts.script.gamepad.buttons[0] = 0;
        loops(tele, 3);
        start(tele);
        assertEquals(2, tele.state().sup.heldCount);
    }

    @Test
    public void anUnknownCountIsPurgedByCollectWithTheIntakeOff() {
        Robot tele = opMode(MatchInputs.Kind.TELEOP);
        start(tele);
        assertTrue(!tele.state().sup.countKnown);
        parts.script.gamepad.buttons[0] = GamepadInputs.RIGHT_BUMPER;
        double lane = 0.0;
        for (int i = 0; i < 100 && !tele.state().sup.countKnown; i++) {
            loops(tele, 1);
            if (!tele.state().sup.countKnown) {
                assertEquals("nothing may come in while the count is unknown", 0.0,
                        ((Superstructure) tele.hooks().superstructure).index.intakePower(), 0.0);
                lane = Math.max(lane, ((Superstructure) tele.hooks().superstructure).index.indexerPower());
            }
        }
        assertTrue("the lane ran", lane > 0.0);
        assertTrue(tele.state().sup.countKnown);
        assertEquals(0, tele.state().sup.heldCount);
    }
}
