package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.world.HiveCarry;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.junit.Test;

/** The side our HIVE's up CELL is on reaches TeleOp from AUTO, or TeleOp knows nothing; a tag always wins. */
public class HiveHandoffTest {
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private final HiveCarry carry = new HiveCarry();

    private Robot opMode(MatchInputs.Kind kind, Alliance alliance) {
        parts.script.match.opModeKind = kind;
        parts.script.match.alliance = alliance;
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        Robot r = kind == MatchInputs.Kind.AUTO ? RobotFactory.auto(parts, clock, KineticPort.NONE, null)
                : RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        r.hiveCarry(carry);
        loops(r, 3);
        return r;
    }

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    private void start(Robot r) {
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        loops(r, 3);
    }

    /** Tag frames that show our up CELL on {@code audience}, then the TIP window runs out. */
    private void see(Robot r, Alliance alliance, boolean audience) {
        int hive = alliance == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        int fit = audience ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
        for (int i = 0; i < 4; i++) {
            loops(r, 5);
            r.localization().hives().reportFit(hive, fit, r.loopContext().nowNs);
        }
        loops(r, 120);
        r.localization().hives().reportFit(hive, fit, r.loopContext().nowNs);
        loops(r, 1);
    }

    /** A whole AUTO with {@code tips} TIPs of our HIVE, each seen. Returns the side at its end. */
    private boolean auto(Alliance alliance, int tips) {
        Robot auto = opMode(MatchInputs.Kind.AUTO, alliance);
        start(auto);
        boolean audience = alliance == Alliance.RED;
        see(auto, alliance, audience);
        for (int k = 0; k < tips; k++) {
            audience = !audience;
            see(auto, alliance, audience);
        }
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        loops(auto, 1);
        return audience;
    }

    private static boolean side(Robot r) {
        return r.hooks().world.view().ourUpIsAudience();
    }

    @Test
    public void teleOpStartsOnTheSideAutoEndedOn() {
        for (Alliance a : Alliance.values()) {
            for (int tips = 1; tips <= 3; tips++) {
                boolean end = auto(a, tips);
                Robot tele = opMode(MatchInputs.Kind.TELEOP, a);
                assertEquals(a + " " + tips, end, side(tele));
                start(tele);
                assertEquals(a + " " + tips, end, side(tele));
                assertTrue("a logged input, so a replay repeats it", !carry.valid);
            }
        }
    }

    @Test
    public void withoutAFreshAutoOfThisAllianceTheSideIsTheMatchStartOne() {
        for (Alliance a : Alliance.values()) {
            boolean startSide = a == Alliance.RED;
            assertEquals("no AUTO", startSide, side(opMode(MatchInputs.Kind.TELEOP, a)));
        }
        auto(Alliance.BLUE, 1); // ends on audience, RED's start side is audience: carry RED's opposite
        assertEquals("the other alliance's AUTO", true, side(opMode(MatchInputs.Kind.TELEOP, Alliance.RED)));

        auto(Alliance.RED, 1);
        clock.advanceMs(31_000);
        assertEquals("too old", true, side(opMode(MatchInputs.Kind.TELEOP, Alliance.RED)));

        auto(Alliance.RED, 1);
        start(opMode(MatchInputs.Kind.TELEOP, Alliance.RED));
        assertEquals("used up by the first TeleOp", true, side(opMode(MatchInputs.Kind.TELEOP, Alliance.RED)));

        auto(Alliance.RED, 1);
        opMode(MatchInputs.Kind.AUTO, Alliance.RED); // a second AUTO stopped in INIT knows nothing
        assertEquals("another run", true, side(opMode(MatchInputs.Kind.TELEOP, Alliance.RED)));
    }

    @Test
    public void aTagWinsAndAnotherSideMeansAnEmptyCell() {
        auto(Alliance.RED, 1);
        carry.fill[0] = 0.0;
        carry.fill[12] = 1.0;
        Robot tele = opMode(MatchInputs.Kind.TELEOP, Alliance.RED);
        assertEquals("the count comes too", 1.0, tele.hooks().world.view().fillPmf(12), 1e-9);
        start(tele);
        see(tele, Alliance.RED, true);
        assertTrue(side(tele));
        assertTrue("a TIP since: the other CELL", tele.hooks().world.view().fillPmf(12) < 0.05);
    }

    /** A volley after the last tag frame may have tipped the HIVE unseen. */
    @Test
    public void aBallFiredAfterTheLastSightingMakesTheSideUnknown() {
        WorldModel world = new WorldModel(PartnerPreset.P1_LEAVE_PARK);
        HiveModel hives = new HiveModel();
        world.attachHives(hives);
        Inputs in = new Inputs();
        RobotState s = new RobotState();
        LoopContext ctx = new LoopContext();
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
        for (int i = 0; i < 4; i++) {
            clock.advanceMs(100);
            ctx.nowNs = clock.nowNs;
            hives.reportFit(TagMap.HIVE_RED, HiveModel.FIT_AUD_UP, ctx.nowNs);
            world.update(in, s, ctx);
        }
        world.writeCarry(carry);
        assertTrue(carry.valid);
        clock.advanceMs(100);
        ctx.nowNs = clock.nowNs;
        hives.reportFit(TagMap.HIVE_RED, HiveModel.FIT_NEITHER, ctx.nowNs + 1);
        world.writeCarry(carry);
        assertFalse("swinging", carry.valid);
        hives.reportFit(TagMap.HIVE_RED, HiveModel.FIT_AUD_UP, ctx.nowNs + 2);
        world.writeCarry(carry);
        assertTrue("seen again, though the TIP window still runs", carry.valid);
        s.sup.launchCount++;
        world.update(in, s, ctx);
        world.writeCarry(carry);
        assertFalse(carry.valid);
    }
}
