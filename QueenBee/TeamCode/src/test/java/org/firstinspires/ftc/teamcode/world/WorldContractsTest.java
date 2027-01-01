package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

/** The world model's seeding, versioning, ball counting, and webcam request, driven by hand-made inputs. */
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

    /** AUTO's masks reach TeleOp's belief; without them (none, or too old) TeleOp starts as it always has. */
    @Test
    public void teleOpKnowsWhichFlowersAutoPulled() {
        WorldModel auto = new WorldModel(PartnerPreset.P0_UNKNOWN);
        FlowerBelief.Carry c = new FlowerBelief.Carry();
        in.match.phase = MatchInputs.Phase.INIT;
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        state.sup.countKnown = true;
        state.sup.heldCount = 0;
        state.poseValid = true;
        loop(auto, 1);
        auto.writeCarry(c, 1L);
        assertFalse("AUTO has not run", c.valid);
        in.match.phase = MatchInputs.Phase.RUNNING;
        loop(auto, 1);
        state.headingRad = 0.0;
        state.xM = StaticMap.flowerX(0) - QbConfig.Size.EXTENT_FRONT_M - WorldModel.MOUTH_AHEAD_M;
        state.yM = StaticMap.flowerY(0);
        state.sup.heldCount = 1;
        loop(auto, 1);
        auto.writeCarry(c, 2L);
        assertTrue(c.valid);
        assertEquals("red's wall FLOWER", 1, c.pulled);
        assertEquals(0b1110, c.left);

        in.match.phase = MatchInputs.Phase.INIT;
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        WorldModel none = new WorldModel(PartnerPreset.P0_UNKNOWN);
        loop(none, 1);
        assertEquals(FlowerState.FULL, none.view().flowerState(WorldView.FLOWER_OUR_WALL));
        assertEquals(2.8, none.view().flowerPollenMean(WorldView.FLOWER_OUR_REAR), 1e-12);
        assertFalse(none.view().flowerLeftByAuto(WorldView.FLOWER_OUR_REAR));

        in.match.flowersPulled = c.pulled;
        in.match.flowersLeft = c.left;
        WorldModel tele = new WorldModel(PartnerPreset.P0_UNKNOWN);
        loop(tele, 2);
        assertEquals(FlowerState.RELEASED, tele.view().flowerState(WorldView.FLOWER_OUR_WALL));
        assertFalse(tele.view().flowerLeftByAuto(WorldView.FLOWER_OUR_WALL));
        assertEquals(FlowerState.FULL, tele.view().flowerState(WorldView.FLOWER_OUR_REAR));
        assertEquals(4.0, tele.view().flowerPollenMean(WorldView.FLOWER_OUR_REAR), 0.0);
        assertTrue(tele.view().flowerLeftByAuto(WorldView.FLOWER_OUR_REAR));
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
        double mouth = QbConfig.Size.EXTENT_FRONT_M + WorldModel.MOUTH_AHEAD_M;
        state.xM = w.view().ballXM(0);
        state.yM = w.view().ballYM(0) + mouth;
        state.headingRad = -Math.PI / 2.0;
        state.sup.heldCount = 1;
        loop(w, 1);
        assertEquals(garden - 1, countSource(w.view(), WorldView.SOURCE_PRIOR_GARDEN));
        assertNotEquals(v0, w.view().worldVersion());

        // A volley of one POLLEN: the pmf moves up by 1 eq times the hit chance.
        state.sup.firedPiece = BallType.POLLEN;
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

    @Test
    public void aNoShowLeavesFourPollenInOurLoadingZone() {
        WorldModel w = new WorldModel(PartnerPreset.P7_NO_SHOW);
        loop(w, 1);
        assertEquals(4, countSource(w.view(), WorldView.SOURCE_PRIOR_LOADING_ZONE));
        assertEquals(4, countSource(w.view(), WorldView.SOURCE_PRIOR_GARDEN));
    }
}
