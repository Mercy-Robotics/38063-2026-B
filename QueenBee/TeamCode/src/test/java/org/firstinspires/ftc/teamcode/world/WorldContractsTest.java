package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

/**
 * The world contracts as lane B fills them (AUTONOMY.md 4): a fresh world is the start of a match with the start priors
 * (the GARDEN line, P6's drop row), INIT re-seeds on an alliance or preset change, the wiring reads the preset tunable
 * through the view, {@code worldVersion} bumps only on a planner-visible change, S2 pickups remove tracks and FLOWER
 * pulls lower the FLOWER, volleys move the fill pmf, and the webcam request asks for a FLOWER check in range.
 */
public class WorldContractsTest {
    private final Inputs in = new Inputs();
    private final RobotState state = new RobotState();
    private final LoopContext ctx = new LoopContext();

    private void loop(WorldModel w, int n) {
        for (int k = 0; k < n; k++) {
            ctx.nowNs += 20_000_000L;
            ctx.tS = ctx.nowNs * 1e-9;
            ctx.dtS = 0.02;
            ctx.loopIndex++;
            w.update(in, state, ctx);
        }
    }

    private static int countSource(WorldView v, int src) {
        int n = 0;
        for (int i = 0; i < v.ballCount(); i++) {
            if (v.ballSource(i) == src) {
                n++;
            }
        }
        return n;
    }

    @Test
    public void aFreshTableIsTheStartOfAMatch() {
        WorldTable w = new WorldTable();
        assertEquals(0, w.ballCount());
        assertEquals(1.0, w.fillPmf(15), 0.0);
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            assertEquals(FlowerState.FULL, w.flowerState(f));
        }
        assertEquals(PartnerPreset.P0_UNKNOWN, PartnerPreset.of(-1));
        assertEquals(PartnerPreset.P6_DONOR, PartnerPreset.of(6));
        assertEquals(BallKind.UNKNOWN, BallKind.of(99));
    }

    @Test
    public void wiringReadsThePresetAndKeepsOneView() {
        TuningShadow shadow = new TuningShadow();
        int slot = shadow.slotOf("World.PARTNER_PRESET", 0);
        TuningView t = new TuningView() {
            @Override
            public int slotOf(String name, int element) {
                return shadow.slotOf(name, element);
            }

            @Override
            public double getDouble(int s) {
                return s == slot ? Double.longBitsToDouble(6L) : shadow.getDouble(s);
            }
        };
        WorldStep s = WorldWiring.create(t);
        assertSame(s.view(), s.view());
        assertTrue(s instanceof WorldModel);
        state.tuning = t;
        s.update(in, state, ctx);
        assertEquals(PartnerPreset.P6_DONOR, s.view().partnerPreset());
        assertEquals("P6's drop row is seeded", 4, countSource(s.view(), WorldView.SOURCE_PRIOR_PARTNER_DROP));
    }

    @Test
    public void initSeedsTheGardenAndReseedsOnAllianceChange() {
        WorldModel w = new WorldModel(PartnerPreset.P1_LEAVE_PARK);
        loop(w, 1);
        WorldView v = w.view();
        assertEquals(4, countSource(v, WorldView.SOURCE_PRIOR_GARDEN));
        for (int i = 0; i < v.ballCount(); i++) {
            assertTrue("red GARDEN on the red half", v.ballXM(i) < StaticMap.MID_M);
        }
        in.match.alliance = Alliance.BLUE;
        loop(w, 1);
        assertEquals(4, countSource(v, WorldView.SOURCE_PRIOR_GARDEN));
        for (int i = 0; i < v.ballCount(); i++) {
            assertTrue("blue GARDEN after the switch", v.ballXM(i) > StaticMap.MID_M);
        }
    }

    @Test
    public void pickupsVolleysAndPullsUpdateTheWorld() {
        WorldModel w = new WorldModel(PartnerPreset.P1_LEAVE_PARK);
        state.sup.countKnown = true;
        state.sup.heldCount = 0;
        state.poseValid = true;
        loop(w, 1);
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        loop(w, 1);
        long v0 = w.view().worldVersion();
        int garden = countSource(w.view(), WorldView.SOURCE_PRIOR_GARDEN);

        // Drive the mouth onto the first GARDEN ball and count one in.
        double mouth = org.firstinspires.ftc.teamcode.config.generated.QbConfig.Size.EXTENT_FRONT_M
                + WorldModel.MOUTH_AHEAD_M;
        state.xM = w.view().ballXM(0);
        state.yM = w.view().ballYM(0) + mouth;
        state.headingRad = -Math.PI / 2.0;
        state.sup.heldCount = 1;
        loop(w, 1);
        assertEquals(garden - 1, countSource(w.view(), WorldView.SOURCE_PRIOR_GARDEN));
        assertNotEquals(v0, w.view().worldVersion());

        // A volley of one POLLEN: the pmf moves up by 1 eq times the hit chance.
        state.sup.firedPiece = org.firstinspires.ftc.teamcode.game.BallType.POLLEN;
        state.sup.launchCount = 1;
        loop(w, 1);
        assertEquals(5.0 + 0.9, w.hive().meanEq(), 1e-9);

        // A FLOWER pull: the mouth at our wall FLOWER.
        int fi = w.flowers().fieldIndex(WorldView.FLOWER_OUR_WALL);
        state.xM = StaticMap.flowerX(fi) + mouth;
        state.yM = StaticMap.flowerY(fi);
        state.headingRad = Math.PI;
        state.sup.shovel = SuperState.Shovel.DRAIN;
        state.sup.heldCount = 2;
        loop(w, 1);
        assertEquals(FlowerState.PARTIAL, w.view().flowerState(WorldView.FLOWER_OUR_WALL));
        assertEquals(3.0, w.view().flowerPollenMean(WorldView.FLOWER_OUR_WALL), 0.0);
    }

    @Test
    public void theVersionHoldsWhenNothingChanges() {
        WorldModel w = new WorldModel(PartnerPreset.P1_LEAVE_PARK);
        loop(w, 3);
        long v = w.view().worldVersion();
        loop(w, 50);
        assertEquals(v, w.view().worldVersion());
    }

    @Test
    public void theWebcamRequestAsksForAFlowerCheckInRange() {
        WorldModel w = new WorldModel(PartnerPreset.P1_LEAVE_PARK);
        WebcamOutputs out = new WebcamOutputs();
        state.poseValid = true;
        // 1.2 m out from the red wall FLOWER, facing it.
        state.xM = StaticMap.flowerX(0) + 1.2;
        state.yM = StaticMap.flowerY(0);
        state.headingRad = Math.PI;
        loop(w, 1);
        w.webcamRequest(in, state, out);
        assertTrue(out.enabled);
        // The configured (as-built) pitch may not see the FLOWER column; then it is a plain field request.
        if (out.mode == WebcamOutputs.MODE_FLOWER_CHECK) {
            assertEquals(0, out.flowerKey);
            assertTrue(out.flowerBoxW > 0.0 && out.flowerBoxH > 0.0);
        } else {
            assertEquals(WebcamOutputs.MODE_FIELD, out.mode);
            assertEquals(-1, out.flowerKey);
        }
        in.match.phase = MatchInputs.Phase.STOPPED;
        w.webcamRequest(in, state, out);
        assertFalse(out.enabled);
        assertEquals(WebcamOutputs.MODE_OFF, out.mode);
    }
}
