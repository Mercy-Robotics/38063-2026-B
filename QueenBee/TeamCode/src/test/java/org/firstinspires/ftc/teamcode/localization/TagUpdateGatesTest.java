package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.junit.Test;

/** Every tag refusal alone, the order when two hold at once, INIT refinement, and the first lock. */
public class TagUpdateGatesTest {
    private static final double DEG = Math.PI / 180.0;

    /** A seeded rig at the viewing pose with both HIVEs confirmed and the histories full: the next frame is accepted. */
    private static LocFixtures.Rig ready() {
        return ready(new LocFixtures.View());
    }

    private static LocFixtures.Rig ready(LocFixtures.View view) {
        LocFixtures.Rig rig = new LocFixtures.Rig(view);
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed();
        return rig.warm(5);
    }

    private interface Change {
        void apply(LocFixtures.Rig rig);
    }

    /** Renders a frame, applies {@code c} to the rig's inputs, steps once, and returns the frame's reason. */
    private static RejectReason after(LocFixtures.Rig rig, Change c) {
        rig.frame();
        c.apply(rig);
        rig.step(0.02);
        return rig.loc.tagOut().reason;
    }

    private static RejectReason one(Change c) {
        return after(ready(), c);
    }

    @Test
    public void aCleanFrameIsAcceptedInFullMode() {
        LocFixtures.Rig rig = ready();
        assertEquals(RejectReason.NONE, after(rig, r -> { }));
        TagUpdate.Out out = rig.loc.tagOut();
        assertTrue(out.sent);
        assertTrue(out.accepted);
        assertEquals(TagSolver.Mode.FULL, out.mode);
        assertEquals(1, out.solves);
        assertEquals(3, out.iterations);
    }

    @Test
    public void frameGatesEachAlone() {
        assertEquals(RejectReason.TAGS_DISABLED,
                after(ready(new LocFixtures.View().with(l -> l.tagParams.enabled = false)), r -> { }));
        assertEquals(RejectReason.LL_DISCONNECTED, one(r -> r.ll.connected = false));
        assertEquals(RejectReason.WRONG_PIPELINE, one(r -> r.ll.pipeline = 3));
        assertEquals(RejectReason.NO_TAGS, one(r -> r.ll.tagCount = 0));
        LocFixtures.Rig dup = ready();
        after(dup, r -> { });
        dup.step(0.02); // the same frame key again
        assertEquals(RejectReason.DUPLICATE, dup.loc.tagOut().reason);
        assertEquals(RejectReason.CAMERA_POSE_UNKNOWN, one(r -> r.f.turretZeroValid = false));
        assertEquals(RejectReason.ROBOT_TILTED, one(r -> r.sig.tiltState = TiltState.TILT_UNKNOWN));
        assertEquals(RejectReason.ROBOT_TILTED, one(r -> {
            r.sig.tiltState = TiltState.TILTED;
            r.sig.tiltRad = 5 * DEG;
        }));
        assertEquals(RejectReason.UNKNOWN_TAG, one(r -> {
            for (int i = 0; i < r.ll.tagCount; i++) {
                r.ll.tagId[i] = 12;
            }
        }));
    }

    @Test
    public void staleWhenOldAndWhenCapturedAfterTheRead() {
        LocFixtures.Rig old = ready();
        old.captureLatencyMs = 120.0; // over LL_MAX_AGE_MS
        assertEquals(RejectReason.STALE, after(old, r -> { }));
        LocFixtures.Rig future = ready();
        future.captureLatencyMs = -40.0; // a capture time after the read: a clock fault
        future.targetingLatencyMs = 0.0;
        assertEquals(RejectReason.STALE, after(future, r -> { }));
    }

    @Test
    public void hiveGates() {
        LocFixtures.Rig unknown = new LocFixtures.Rig();
        unknown.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().warm(5);
        assertEquals(RejectReason.HIVE_STATE_UNKNOWN, after(unknown, r -> { }));
        LocFixtures.Rig tip = ready();
        tip.hiveAudUpRed = !tip.hiveAudUpRed; // the HIVEs tipped since they were confirmed
        tip.hiveAudUpBlue = !tip.hiveAudUpBlue;
        assertEquals(RejectReason.TAG_ON_MOVING_CELL, after(tip, r -> { }));
        LocFixtures.Rig opp = ready(new LocFixtures.View().with(l -> l.tagParams.useOpponentHiveTags = false));
        opp.match.alliance = Alliance.RED;
        RejectReason r = after(opp, x -> { });
        int blue = 0;
        for (int i = 0; i < opp.ll.tagCount; i++) {
            if (TagMap.hiveOf(opp.ll.tagId[i]) == TagMap.HIVE_BLUE) {
                blue++;
            }
        }
        assertTrue(blue > 0);
        assertTrue("red tags still used: " + r, r == RejectReason.NONE || blue == opp.ll.tagCount);
        assertEquals(0, opp.loc.tagOut().tagMask & blueMask());
    }

    private static int blueMask() {
        int m = 0;
        for (int id = TagMap.ID_MIN; id < TagMap.ID_MIN + TagMap.COUNT; id++) {
            if (TagMap.hiveOf(id) == TagMap.HIVE_BLUE) {
                m |= TagMap.bit(id);
            }
        }
        return m;
    }

    @Test
    public void notGoalTagIsADropNotARefusal() {
        LocFixtures.Rig rig = ready(new LocFixtures.View().with(l -> l.tagParams.preferGoalTags = true));
        rig.frame();
        int hive = TagMap.hiveOf(rig.ll.tagId[0]);
        int cell = TagMap.cellOf(rig.ll.tagId[0]);
        rig.loc.setGoalCell(hive, cell);
        rig.step(0.02);
        TagUpdate.Out out = rig.loc.tagOut();
        assertEquals(RejectReason.NONE, out.reason);
        for (int id = TagMap.ID_MIN; id < TagMap.ID_MIN + TagMap.COUNT; id++) {
            if ((out.tagMask & TagMap.bit(id)) != 0) {
                assertEquals(hive, TagMap.hiveOf(id));
                assertEquals(cell, TagMap.cellOf(id));
            }
        }
    }

    @Test
    public void rateGates() {
        // a 4 deg heading spike in the loop before the read: 200 deg/s inside [t_cap - exposure, t_read]
        LocFixtures.Rig spin = ready();
        spin.h += 4 * DEG;
        assertEquals(RejectReason.TURNING_TOO_FAST, after(spin, r -> { }));
        // the same turret spike with the robot turning back: the camera holds still, the turret does not
        LocFixtures.Rig tur = ready();
        tur.turretRad += 4 * DEG;
        tur.h -= 4 * DEG;
        tur.step(0.02);
        assertEquals(RejectReason.TURRET_MOVING_TOO_FAST, after(tur, r -> { }));
        // a slow turret reversal inside the backlash hold
        LocFixtures.Rig rev = ready();
        for (int i = 0; i < 3; i++) {
            rev.turretRad += 0.5 * DEG;
            rev.h -= 0.5 * DEG;
            rev.step(0.02);
        }
        rev.turretRad -= 0.5 * DEG;
        rev.h += 0.5 * DEG;
        rev.step(0.02);
        assertEquals(RejectReason.TURRET_MOVING_TOO_FAST, after(rev, r -> { }));
        // 1.5 m/s along the field
        LocFixtures.Rig fast = ready();
        for (int i = 0; i < 4; i++) {
            fast.y -= 0.03;
            fast.step(0.02);
        }
        fast.y -= 0.03;
        assertEquals(RejectReason.MOVING_TOO_FAST, after(fast, r -> { }));
    }

    @Test
    public void solveGates() {
        assertEquals(RejectReason.TOO_FAR, after(ready(new LocFixtures.View().set("MAX_TAG_RANGE_M", 0.5)), r -> { }));
        LocFixtures.Rig noisy = ready();
        noisy.camera.noiseRad = 2 * DEG;
        assertEquals(RejectReason.RESIDUAL_TOO_BIG, after(noisy, r -> { }));
        LocFixtures.Rig pitched = ready();
        pitched.camera.pitchError = 2 * DEG; // the solve's dphi is over 3 sigma of the pitch prior
        assertEquals(RejectReason.PITCH_SOLVE_OFF, after(pitched, r -> { }));
        LocFixtures.Rig out = new LocFixtures.Rig();
        out.at(FieldConfig.FIELD_SIZE_M + 0.15, LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth()
                .hivesConfirmed().warm(5);
        assertEquals(RejectReason.OUT_OF_BOUNDS, after(out, r -> { }));
    }

    @Test
    public void aCenterInsideTheHiveFrameIsOutOfBounds() {
        TagUpdate t = new TagUpdate(new TagUpdate.Params(), CameraChain.fromConfig());
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        assertTrue("under the HIVE frame", t.outOfBounds(mid, mid, 0.0));
        assertTrue(t.outOfBounds(mid + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - 0.01, mid, 0.0));
        assertFalse("beside the frame", t.outOfBounds(mid + FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + 0.30, mid, 0.0));
        assertFalse("in front of the frame", t.outOfBounds(mid, mid - FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - 0.30, 0.0));
    }

    @Test
    public void headingJumpAtTheAutoAndTeleopLimits() {
        LocFixtures.Rig tele = ready(); // on by default
        tele.odoErrH = 5 * DEG; // the odometry heading is 5 deg off: under the 10 deg TeleOp limit
        tele.warm(10); // the step leaves the rate window
        assertEquals(RejectReason.NONE, after(tele, r -> { }));
        assertFalse(tele.loc.tagOut().demoted);

        LocFixtures.Rig auto = ready();
        auto.match.opModeKind = MatchInputs.Kind.AUTO;
        auto.odoErrH = 5 * DEG; // over the 4 deg AUTO limit: demoted to XY, heading held
        auto.warm(10);
        assertEquals(RejectReason.HEADING_JUMP, after(auto, r -> { }));
        TagUpdate.Out o = auto.loc.tagOut();
        assertTrue(o.demoted);
        assertTrue(o.sent);
        assertEquals(10.0, o.sHRad, 0.0);

        LocFixtures.Rig tele11 = ready();
        tele11.odoErrH = 11 * DEG;
        tele11.warm(10);
        assertEquals(RejectReason.HEADING_JUMP, after(tele11, r -> { }));

        LocFixtures.Rig off = ready(new LocFixtures.View().with(l -> l.tagParams.headingJumpEnabled = false));
        off.match.opModeKind = MatchInputs.Kind.AUTO;
        off.odoErrH = 5 * DEG;
        off.warm(10);
        assertEquals(RejectReason.NONE, after(off, r -> { }));
    }

    @Test
    public void d2GateAndEstimatorReasons() {
        LocFixtures.Rig d2 = ready(new LocFixtures.View().with(l -> l.tagParams.d2GateEnabled = true));
        d2.x += 0.10;
        d2.ox0 += 0.10;
        assertEquals(RejectReason.TAG_INCONSISTENT, after(d2, r -> { }));
        // the estimator's own jump gate (maxJumpIn, here 2 in): a 0.1 m (3.9 in) disagreement is EST_JUMP
        LocFixtures.Rig jump = ready(new LocFixtures.View().with(l -> l.setEstimatorMaxJumpInches(2.0)));
        jump.x += 0.10;
        jump.ox0 += 0.10;
        assertEquals(RejectReason.EST_JUMP, after(jump, r -> { }));
        assertTrue(jump.loc.tagOut().sent);
        assertFalse(jump.loc.tagOut().accepted);
    }

    @Test
    public void theOrderWhenTwoHold() {
        assertEquals(RejectReason.LL_DISCONNECTED, one(r -> {
            r.ll.connected = false;
            r.ll.pipeline = 3;
        }));
        assertEquals(RejectReason.WRONG_PIPELINE, one(r -> {
            r.ll.pipeline = 3;
            r.ll.tagCount = 0;
        }));
        LocFixtures.Rig staleAndUnknown = ready();
        staleAndUnknown.captureLatencyMs = 120.0;
        assertEquals(RejectReason.STALE, after(staleAndUnknown, r -> r.f.turretZeroValid = false));
        assertEquals(RejectReason.CAMERA_POSE_UNKNOWN, one(r -> {
            r.f.turretZeroValid = false;
            r.sig.tiltState = TiltState.TILT_UNKNOWN;
        }));
        assertEquals(RejectReason.ROBOT_TILTED, one(r -> {
            r.sig.tiltState = TiltState.TILT_UNKNOWN;
            for (int i = 0; i < r.ll.tagCount; i++) {
                r.ll.tagId[i] = 12;
            }
        }));
        LocFixtures.Rig spinFar = ready(new LocFixtures.View().set("MAX_TAG_RANGE_M", 0.5));
        spinFar.h += 4 * DEG;
        assertEquals(RejectReason.TURNING_TOO_FAST, after(spinFar, r -> { }));
        LocFixtures.Rig farNoisy = ready(new LocFixtures.View().set("MAX_TAG_RANGE_M", 0.5));
        farNoisy.camera.noiseRad = 2 * DEG;
        assertEquals(RejectReason.TOO_FAR, after(farNoisy, r -> { }));
        LocFixtures.Rig noisyPitched = ready();
        noisyPitched.camera.noiseRad = 2 * DEG;
        noisyPitched.camera.pitchError = 2 * DEG;
        assertEquals(RejectReason.RESIDUAL_TOO_BIG, after(noisyPitched, r -> { }));
    }

    @Test
    public void initRefinementSendsTheMeanOnce() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.match.phase = MatchInputs.Phase.INIT;
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]);
        rig.seed.set(PoseSeed.Kind.START, rig.x + 0.04, rig.y - 0.03, rig.h, 0.003, 0.025, 1.5 * DEG, 0.0,
                rig.ctx.nowNs); // the start pose is 50 mm off the truth: within the 100 mm refinement window
        rig.loc.seed(rig.seed);
        rig.hivesConfirmed().warm(5);
        int sent = 0;
        boolean refined = false;
        for (int i = 0; i < 8; i++) {
            after(rig, r -> { });
            sent += rig.loc.tagOut().sent ? 1 : 0;
            refined |= rig.loc.tagOut().initRefined;
        }
        assertTrue(refined);
        assertEquals(1, sent);
        assertEquals(rig.x, rig.pose.xM, 0.02);
        assertEquals(rig.y, rig.pose.yM, 0.02);
    }

    @Test
    public void initRefinementRepeatsUntilTheHeadingFits() {
        for (double errDeg : new double[] {-15.0, -6.0, 6.0, 15.0}) {
            LocFixtures.Rig rig = new LocFixtures.Rig();
            rig.match.phase = MatchInputs.Phase.INIT;
            rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]);
            rig.seed.set(PoseSeed.Kind.START, rig.x, rig.y, rig.h + errDeg * DEG, 0.003, 0.025, 1.5 * DEG, 0.0,
                    rig.ctx.nowNs);
            rig.loc.seed(rig.seed);
            rig.hivesConfirmed().warm(5);
            for (int i = 0; i < 25; i++) {
                after(rig, r -> { });
            }
            assertFalse(errDeg + ": it stops once the heading fits", rig.loc.tagOut().sent);
            // under the 4 deg AUTO heading gate, so the cameras can still correct the rest after START
            assertEquals(errDeg + "", 0.0, LocFixtures.wrap(rig.pose.headingRad - rig.h), 3.5 * DEG);
            assertEquals(rig.x, rig.pose.xM, 0.02);
            assertEquals(rig.y, rig.pose.yM, 0.02);
        }
    }

    @Test
    public void firstLockFromLost() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).hivesConfirmed().warm(5); // never seeded
        assertFalse(rig.loc.rangeLayer().seeded());
        boolean locked = false;
        for (int i = 0; i < 5 && !locked; i++) {
            after(rig, r -> { });
            locked = rig.loc.tagOut().firstLock;
        }
        assertTrue(locked);
        assertTrue(rig.loc.rangeLayer().seeded());
        rig.step(0.02);
        assertEquals(rig.x, rig.pose.xM, 0.03);
        assertEquals(rig.y, rig.pose.yM, 0.03);
        assertEquals(0.0, LocFixtures.wrap(rig.pose.headingRad - rig.h), 1.0 * DEG);
    }

    /** An unchecked zero {@code errDeg} below the true angle, after {@code frames} noisy frames at 20 ms. */
    private static LocFixtures.Rig unchecked(double errDeg, int frames, Change each) {
        LocFixtures.Rig rig = ready();
        rig.camera.noiseRad = 0.1 * DEG;
        rig.f.turretZeroChecked = false;
        rig.loc.setMechanismZeros(-errDeg * DEG, 0L);
        rig.step(0.02);
        rig.step(0.02);
        for (int i = 0; i < frames; i++) {
            after(rig, each);
            assertFalse("the pose took a tag by an unchecked zero", rig.loc.tagOut().sent);
        }
        return rig;
    }

    @Test
    public void theTagsMeasureAnUncheckedTurretZero() {
        for (double err : new double[] {0.0, 2.0, 12.0, 20.0, 60.0, 120.0, 250.0}) {
            LocFixtures.Rig rig = unchecked(err, 10, r -> { });
            assertEquals(err + " deg", 0.0, org.firstinspires.ftc.teamcode.math.Angles.normalize(
                    rig.loc.tagOut().turretResidRad - err * DEG), 1.5 * DEG);
            assertTrue("too few frames", Double.isNaN(unchecked(err, 4, r -> { }).loc.tagOut().turretResidRad));
        }
    }

    /** A misread ID, now and then or in every frame, and a turned heading nobody trusts never condemn a good zero. */
    @Test
    public void aWrongTagNeverCondemnsAGoodTurretZero() {
        for (int every = 1; every <= 4; every++) {
            for (int tag = 0; tag < 3; tag++) {
                int[] k = {0};
                int e = every;
                int t = tag;
                unchecked(0.0, 40, r -> {
                    double resid = r.loc.tagOut().turretResidRad;
                    assertTrue("every " + e + ", tag " + t + ": " + Math.toDegrees(resid), !(Math.abs(resid) > 6 * DEG));
                    if (k[0]++ % e == 0) {
                        int i = t % r.ll.tagCount;
                        r.ll.tagId[i] = TagMap.ID_MIN + (r.ll.tagId[i] - TagMap.ID_MIN + 5) % TagMap.COUNT;
                    }
                });
            }
        }
        LocFixtures.Rig rig = unchecked(0.0, 10, r -> r.sig.headingSuspect = true);
        assertTrue(Double.isNaN(rig.loc.tagOut().turretResidRad));
    }

    /** One tag still in view counts as seen; a silent or absent camera is no view at all. */
    @Test
    public void theTagViewTellsNoTagFromNoCamera() {
        LocFixtures.Rig rig = ready();
        after(rig, r -> r.ll.tagCount = 1);
        assertEquals(1, rig.loc.tagOut().tagView);
        after(rig, r -> r.ll.tagCount = 0);
        assertEquals(-1, rig.loc.tagOut().tagView);
        for (int i = 0; i < 30; i++) {
            rig.ll.readNs += 20_000_000L; // the copy is newer, the frame is not
            rig.step(0.02); // no new frame
        }
        assertEquals(0, rig.loc.tagOut().tagView);
        after(rig, r -> r.ll.connected = false);
        assertEquals(0, rig.loc.tagOut().tagView);
    }

    /** A good hand zero no tag has judged yet: pose errors and a HIVE side believed wrong never make it look wrong. */
    @Test
    public void aGoodHandZeroStaysWhenThePoseOrTheHiveSideIsWrong() {
        String[] names = {"clean", "30 cm", "heading 5 deg", "side wrong or tipped"};
        for (int c = 0; c < names.length; c++) {
            LocFixtures.Rig rig = ready();
            rig.f.turretZeroUntagged = true;
            if (c == 1) {
                rig.odoErrX = 0.3;
            } else if (c == 2) {
                rig.odoErrH = 5 * DEG;
            } else if (c == 3) {
                rig.hiveAudUpRed = !rig.hiveAudUpRed;
                rig.hiveAudUpBlue = !rig.hiveAudUpBlue;
            }
            boolean agreed = false;
            for (int i = 0; i < 40; i++) {
                after(rig, r -> { });
                double resid = rig.loc.tagOut().turretResidRad;
                assertTrue(names[c] + ": " + Math.toDegrees(resid), !(Math.abs(resid) > 6 * DEG));
                agreed |= !Double.isNaN(resid);
            }
            assertTrue("the clean view agrees", c != 0 || agreed);
        }
    }

    /**
     * A second sighting counts only along a clearly other direction from the camera to the tag: turning on the spot and
     * driving along that direction teach nothing about a pose that is 35 cm off.
     */
    @Test
    public void aGoodHandZeroStaysWhenTheRobotOnlyTurnsOrDrivesTowardTheTagWithThePoseOff() {
        for (int c = 0; c < 2; c++) {
            LocFixtures.Rig rig = new LocFixtures.Rig(new LocFixtures.View());
            rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).hivesConfirmed();
            rig.f.turretZeroUntagged = true;
            // seeded off across the line to the tag, and sure of it: over 6 deg and 3 sigma from here
            rig.seed.set(PoseSeed.Kind.START, rig.x, rig.y + 0.35, rig.h, 0.003, 0.025, 1.5 * DEG, 0.0, rig.ctx.nowNs);
            rig.loc.seed(rig.seed);
            rig.warm(5);
            assertEquals("the error is seen", RejectReason.CAMERA_POSE_UNKNOWN, after(rig, r -> { }));
            double h = rig.h;
            double x = rig.x;
            double y = rig.y;
            double t = rig.turretRad;
            double tagDir = StrictMath.atan2(FieldConfig.FIELD_SIZE_M / 2.0 - y, FieldConfig.FIELD_SIZE_M / 2.0 - x);
            for (int i = 0; i < 100; i++) {
                double k = i / 99.0;
                if (c == 0) {
                    rig.h = h + 20 * DEG * Math.min(1.0, 2.0 * k);
                    rig.turretRad = t - (rig.h - h); // the turret stays on the tag, as it aims
                } else {
                    rig.x = x + 0.5 * k * StrictMath.cos(tagDir);
                    rig.y = y + 0.5 * k * StrictMath.sin(tagDir);
                }
                after(rig, r -> { });
                double resid = rig.loc.tagOut().turretResidRad;
                assertTrue((c == 0 ? "turned: " : "drove: ") + Math.toDegrees(resid), !(Math.abs(resid) > 6 * DEG));
            }
        }
    }

    /** Standing, one view says nothing twice; driven 50 deg round the tag, the same error shows and counts. */
    @Test
    public void aHandZeroTwentyDegreesWrongIsReportedOnceTheDirectionToTheTagHasTurned() {
        LocFixtures.Rig rig = ready();
        rig.f.turretZeroUntagged = true;
        rig.loc.setMechanismZeros(-20 * DEG, 0L);
        for (int i = 0; i < 20; i++) {
            after(rig, r -> { });
            assertTrue("one view", Double.isNaN(rig.loc.tagOut().turretResidRad));
        }
        double[] tag = new double[3];
        TagMap.center(rig.ll.tagId[0], TagMap.hiveOf(rig.ll.tagId[0]) == TagMap.HIVE_RED ? rig.hiveAudUpRed
                : rig.hiveAudUpBlue, tag);
        double x = rig.x;
        double y = rig.y;
        double h = rig.h;
        double resid = Double.NaN;
        for (int i = 1; i <= 200 && Double.isNaN(resid); i++) {
            double a = 50 * DEG * Math.min(1.0, i / 150.0);
            rig.x = tag[0] + StrictMath.cos(a) * (x - tag[0]) - StrictMath.sin(a) * (y - tag[1]);
            rig.y = tag[1] + StrictMath.sin(a) * (x - tag[0]) + StrictMath.cos(a) * (y - tag[1]);
            rig.h = h + a;
            after(rig, r -> { });
            resid = rig.loc.tagOut().turretResidRad;
        }
        assertEquals(20.0, Math.toDegrees(Math.abs(resid)), 3.0);
    }

    /** A pose locked by the unchecked zero agrees with it, so it can't check it. */
    @Test
    public void aPoseLockedByTheZeroDoesNotCheckIt() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).hivesConfirmed();
        rig.f.turretZeroChecked = false;
        for (int i = 0; i < 40; i++) {
            after(rig, r -> { });
            assertTrue(Double.isNaN(rig.loc.tagOut().turretResidRad));
        }
        assertTrue("the lock itself goes on", rig.loc.tagOut().accepted);
    }
}
