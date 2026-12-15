package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.shot.ShotRules;
import org.junit.Test;

/**
 * RuleGuards (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 11; game manual section 11): G402 (AUTO: never past the
 * center line, with a margin and a look-ahead), G403 (no gate turn in AUTO's last {@link RuleGuards#AUTO_LAST_GATE_S}),
 * G404 (at rest by the end), G407 (4 held; a FLOWER touch counts the stack), G408 (opponent NECTAR rejected), G409
 * (no shot while a HIVE falls, no intake near it), G410 (FLOWERs unlock at 1:00 left plus the margin), G418 (no pull
 * with NECTAR on the FLOWER). ShotRules reads its constants from here.
 */
public class RuleGuardsTest {
    private static RuleGuards.In teleop(double tS) {
        RuleGuards.In in = new RuleGuards.In();
        in.teleop = true;
        in.running = true;
        in.tS = tS;
        return in;
    }

    @Test
    public void shotRulesReadsItsConstantsFromHere() {
        assertEquals(RuleGuards.AUTO_LAST_GATE_S, ShotRules.AUTO_LAST_GATE_S, 0.0);
        assertEquals(RuleGuards.END_STOP_MARGIN_S, ShotRules.END_STOP_MARGIN_S, 0.0);
        assertEquals(RuleGuards.FLOWER_UNLOCK_LEFT_S, ShotRules.FLOWER_UNLOCK_LEFT_S, 0.0);
    }

    @Test
    public void theClockStartsAtTheFirstRunningLoop() {
        RuleGuards r = new RuleGuards();
        RuleGuards.In in = teleop(100.0);
        in.running = false;
        r.update(in);
        assertEquals(QbTuning.Match.TELEOP_SEC, r.timeLeftS(), 1e-9);
        in.running = true;
        r.update(in);
        assertEquals(QbTuning.Match.TELEOP_SEC, r.timeLeftS(), 1e-9);
        in.tS = 110.0;
        r.update(in);
        assertEquals(QbTuning.Match.TELEOP_SEC - 10.0, r.timeLeftS(), 1e-9);
    }

    @Test
    public void g404StopsEverythingAtTheEndMargin() {
        RuleGuards r = new RuleGuards();
        RuleGuards.In in = teleop(0.0);
        r.update(in);
        in.tS = QbTuning.Match.TELEOP_SEC - RuleGuards.END_STOP_MARGIN_S - 0.01;
        r.update(in);
        assertFalse(r.g404());
        assertFalse(r.noGateTurn());
        in.tS = QbTuning.Match.TELEOP_SEC - RuleGuards.END_STOP_MARGIN_S + 0.01;
        r.update(in);
        assertTrue(r.g404());
        assertTrue(r.noGateTurn());
        assertFalse(r.stopAll());
        in.tS = QbTuning.Match.TELEOP_SEC + 0.1;
        r.update(in);
        assertTrue(r.stopAll());
        in.running = false;
        in.stopped = true;
        r.update(in);
        assertTrue(r.stopAll());
    }

    @Test
    public void g403StopsTheGateInAutosLastSeconds() {
        RuleGuards r = new RuleGuards();
        RuleGuards.In in = new RuleGuards.In();
        in.auto = true;
        in.running = true;
        r.update(in);
        in.tS = QbTuning.Match.AUTO_SEC - RuleGuards.AUTO_LAST_GATE_S - 0.01;
        r.update(in);
        assertFalse(r.g403());
        in.tS = QbTuning.Match.AUTO_SEC - RuleGuards.AUTO_LAST_GATE_S + 0.01;
        r.update(in);
        assertTrue(r.g403());
        assertTrue(r.noGateTurn());
        assertFalse("G404 is TeleOp's", r.g404());
    }

    @Test
    public void pitAndTuningOpModesAreNotRuled() {
        RuleGuards r = new RuleGuards();
        RuleGuards.In in = new RuleGuards.In();
        in.running = true;
        r.update(in);
        in.tS = 1000.0;
        r.update(in);
        assertFalse(r.stopAll());
        assertFalse(r.g403());
        assertFalse(r.g404());
    }

    @Test
    public void g410UnlocksTheFlowerAtOneMinuteLeftPlusTheMargin() {
        RuleGuards r = new RuleGuards();
        r.setFlowerUnlockMarginS(1.0);
        RuleGuards.In in = teleop(0.0);
        r.update(in);
        in.tS = QbTuning.Match.TELEOP_SEC - RuleGuards.FLOWER_UNLOCK_LEFT_S;
        r.update(in);
        assertFalse("the chime itself is inside the margin", r.flowerUnlocked());
        in.tS += 1.0;
        r.update(in);
        assertTrue(r.flowerUnlocked());
    }

    @Test
    public void g402KeepsTheFootprintOnOurHalfWithTheMargin() {
        RuleGuards.In in = new RuleGuards.In();
        in.auto = true;
        in.running = true;
        in.poseValid = true;
        in.alliance = Alliance.RED;
        in.xM = RuleGuards.CENTER_X_M - 0.5;
        assertFalse(RuleGuards.crossesCenter(in));
        in.xM = RuleGuards.CENTER_X_M - 0.2;
        assertTrue("the front corner is over the line", RuleGuards.crossesCenter(in));
        in.xM = RuleGuards.CENTER_X_M - 0.5;
        in.vxMps = 2.0;
        assertTrue("the look-ahead sees it coming", RuleGuards.crossesCenter(in));
        in.vxMps = 0.0;
        in.alliance = Alliance.BLUE;
        in.xM = RuleGuards.CENTER_X_M + 0.5;
        assertFalse(RuleGuards.crossesCenter(in));
        in.xM = RuleGuards.CENTER_X_M + 0.2;
        assertTrue(RuleGuards.crossesCenter(in));
        RuleGuards r = new RuleGuards();
        r.update(in);
        assertTrue(r.g402());
        in.poseValid = false;
        r.update(in);
        assertFalse("no pose, no G402 decision", r.g402());
    }

    @Test
    public void g407CountsTheFlowerStack() {
        assertTrue(RuleGuards.collectAllowed(3));
        assertFalse(RuleGuards.collectAllowed(4));
        assertTrue(RuleGuards.flowerTouchAllowed(0, 4));
        assertFalse(RuleGuards.flowerTouchAllowed(1, 4));
        assertFalse(RuleGuards.flowerTouchAllowed(-1, 0));
        assertEquals(4, RuleGuards.MAX_CONTROL);
    }

    @Test
    public void g408g409g418() {
        RuleGuards r = new RuleGuards();
        RuleGuards.In in = teleop(0.0);
        in.opponentNectarAboard = true;
        assertTrue(RuleGuards.mustReject(in));
        in.hiveFalling = true;
        r.update(in);
        assertTrue(r.noShot());
        assertFalse(r.intakeOff());
        in.nearHive = true;
        r.update(in);
        assertTrue(r.intakeOff());
        assertTrue(RuleGuards.flowerPullAllowed(in));
        in.flowerNectarSeen = true;
        assertFalse(RuleGuards.flowerPullAllowed(in));
    }
}
