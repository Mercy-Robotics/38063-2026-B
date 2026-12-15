package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.junit.Test;

/**
 * Decision 15 and LOCALIZATION.md 10 (ported from the skeleton test, SI): contact anchors at the GARDEN corner and the
 * LOADING ZONE through the range layer; each anchor reason; FLOWER_DOCK refused while SHOVEL-SPEC-v2 is unapproved (G8).
 * The skeleton's drift record ({@code PoseDrift}) was removed in M3 phase B; {@code DriftMeterTest} covers drift.
 */
public class ContactAnchorsTest {
    private static final double DEG = Math.PI / 180.0;
    private static final long DT_NS = 20_000_000L;
    private static final double FRONT = QbConfig.Size.EXTENT_FRONT_M;
    private static final double HALF_W = QbConfig.Size.EXTENT_LEFT_M;
    private static final double S = FieldConfig.FIELD_SIZE_M;
    private static final double INSET = FieldConfig.FIELD_RAIL_INSET_M;

    /** A range layer seeded at a (drifted) pose, with a loose diagonal covariance. */
    static final class Bed {
        final Kalman3 k3 = new Kalman3();
        final PoseUncertainty u = new PoseUncertainty(k3);
        final RangeLayer rl = new RangeLayer(u, k3);
        final ContactAnchors.Params p = new ContactAnchors.Params();
        final ContactAnchors a = new ContactAnchors(p);
        final UpdateRecord rec = new UpdateRecord();
        long now = 1_000_000_000L;

        Bed(double x, double y, double h) {
            rl.beginLoop(0, 0, 0);
            rl.seed(x, y, h);
            u.resetDiagonal(0.05, 0.05, 3.0 * DEG);
        }

        /** Runs loops for {@code seconds}; returns the number of anchor updates. */
        int run(double seconds, double speed, double omega, double fwd, double left, Alliance al) {
            int n = 0;
            for (double t = 0; t < seconds - 1e-9; t += 0.02) {
                now += DT_NS;
                rl.beginLoop(0, 0, 0);
                if (a.process(now, al, speed, omega, fwd, left, false, rl, rec)) {
                    n++;
                }
            }
            return n;
        }
    }

    @Test
    public void gardenCornerSetsXYAndHeading() {
        double cx = INSET + FRONT;
        double cy = INSET + HALF_W;
        Bed b = new Bed(cx + 0.04, cy - 0.025, 178.5 * DEG); // heading within ANCHOR_HEADING_FIX_MAX_DEG: corrected
        assertEquals(0, b.run(b.p.stallS - 0.05, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(RejectReason.NOT_STALLED, b.a.lastReason());
        assertEquals(1, b.run(0.2, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        double[] corner = new double[3];
        ContactAnchors.redGardenCorner(INSET, corner);
        assertEquals(corner[0], b.rl.bestX(), 0.001);
        assertEquals(corner[1], b.rl.bestY(), 0.001);
        // heading: a 1 deg anchor row against a 3 deg prior takes 90 % of the 1.5 deg error
        assertEquals(Math.PI, Math.abs(b.rl.bestH()), 0.2 * DEG);
        // the contact plane is the rail inset inside the wall face (FieldConfig, CONFIG-GEN.md 4.7)
        assertEquals(FRONT + FieldConfig.FIELD_RAIL_INSET_M, corner[0], 1e-12);
        assertEquals(HALF_W + FieldConfig.FIELD_RAIL_INSET_M, corner[1], 1e-12);
        // once per contact
        assertEquals(0, b.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(RejectReason.ALREADY_FIRED, b.a.lastReason());
        // leaving and coming back fires again
        b.rl.seed(1.0, 1.0, Math.PI);
        b.run(0.04, 0.5, 0.0, 0, 0, Alliance.RED);
        b.rl.seed(cx + 0.01, cy + 0.01, 179.5 * DEG);
        assertEquals(1, b.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
    }

    @Test
    public void gardenNeedsAPushIntoBothWallsAStallAndTheHeading() {
        double cx = INSET + FRONT;
        double cy = INSET + HALF_W;
        Bed front = new Bed(cx, cy, Math.PI);
        assertEquals(0, front.run(1.0, 0.01, 0.0, 0.18, 0.0, Alliance.RED));
        assertEquals(RejectReason.NOT_STALLED, front.a.lastReason());
        Bed moving = new Bed(cx, cy, Math.PI);
        assertEquals(0, moving.run(1.0, 0.3, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(RejectReason.NOT_STALLED, moving.a.lastReason());
        Bed turned = new Bed(cx, cy, 90.0 * DEG);
        assertEquals(0, turned.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(RejectReason.HEADING_OFF, turned.a.lastReason());
        Bed off = new Bed(cx, cy, Math.PI);
        off.p.enabled = false;
        assertEquals(0, off.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(RejectReason.ANCHORS_DISABLED, off.a.lastReason());
    }

    @Test
    public void loadingZoneSetsXOnlyWithTheActualHeading() {
        // a bumper corner stalled 8 deg off square: heading kept, x is the center's distance with the corner touching
        double y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        Bed b = new Bed(INSET + FRONT + 0.05, y, 188.0 * DEG);
        assertEquals(1, b.run(1.0, 0.01, 0.0, 0.2, 0.0, Alliance.RED));
        assertEquals(ContactAnchors.Station.LOADING_ZONE, b.a.lastStation());
        double t = 8.0 * DEG;
        double expectX = INSET + FRONT * Math.cos(t) + HALF_W * Math.sin(t);
        assertEquals(expectX, b.rl.bestX(), 0.001);
        assertTrue(b.rl.bestX() > INSET + FRONT + 0.02);
        assertEquals(y, b.rl.bestY(), 1e-9);
        assertEquals(188.0 * DEG, Angles2.wrapPositive(b.rl.bestH()), 1e-9);
        // outside the zone along the wall: stalled and pushing, but NOT_AT_STATION
        Bed out = new Bed(INSET + FRONT, FieldConfig.ZONE_LOADING_RED_Y_MIN_M - 0.3, Math.PI);
        assertEquals(0, out.run(1.0, 0.01, 0.0, 0.2, 0.0, Alliance.RED));
        assertEquals(RejectReason.NOT_AT_STATION, out.a.lastReason());
    }

    @Test
    public void theGardenCornerKeepsTheHeadingUnlessItIsAlreadyCloseAndStill() {
        double cx = INSET + FRONT;
        double cy = INSET + HALF_W;
        Bed b = new Bed(cx + 0.01, cy + 0.01, 175.0 * DEG); // 5 deg off: x and y fixed with the actual heading
        assertEquals(1, b.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.RED));
        assertEquals(175.0 * DEG, b.rl.bestH(), 1e-6);
        double t = 5.0 * DEG;
        assertEquals(INSET + FRONT * Math.cos(t) + HALF_W * Math.sin(t), b.rl.bestX(), 0.001);
        // turning during the stall: no heading fix either
        Bed turning = new Bed(cx + 0.01, cy + 0.01, 179.0 * DEG);
        assertEquals(1, turning.run(1.0, 0.01, 5.0 * DEG, 0.18, 0.18, Alliance.RED));
        assertEquals(179.0 * DEG, turning.rl.bestH(), 1e-6);
    }

    @Test
    public void aNonzeroRailInsetMovesEachContactedAxisOnce() {
        // field.railInset is 0 until FL-04 measures it; a synthetic 12.7 mm inset (a test number) moves both axes once
        double[] bare = new double[3];
        double[] with = new double[3];
        ContactAnchors.redGardenCorner(0.0, bare);
        ContactAnchors.redGardenCorner(0.0127, with);
        assertEquals(bare[0] + 0.0127, with[0], 1e-12);
        assertEquals(bare[1] + 0.0127, with[1], 1e-12);
        assertEquals(bare[2], with[2], 1e-12);
        assertEquals(FRONT, ContactAnchors.centerFromPlaneM(FRONT, HALF_W, 0.0), 1e-12);
    }

    @Test
    public void blueIsTheHalfTurn() {
        double[] red = new double[3];
        ContactAnchors.redGardenCorner(INSET, red);
        Bed b = new Bed(S - red[0] - 0.01, S - red[1] - 0.01, 0.5 * DEG);
        assertEquals(1, b.run(1.0, 0.01, 0.0, 0.18, 0.18, Alliance.BLUE));
        assertEquals(S - red[0], b.rl.bestX(), 0.001);
        assertEquals(S - red[1], b.rl.bestY(), 0.001);
        assertEquals(0.0, b.rl.bestH(), 0.1 * DEG); // 0.5 deg off, 90 % taken
    }

    @Test
    public void flowerDockIsRefusedWhileShovelV2IsUnapproved() {
        Bed b = new Bed(1.0, 1.0, 0.0);
        assertFalse(b.p.flowerDockEnabled);
        b.now += DT_NS;
        assertFalse(b.a.process(b.now, Alliance.RED, 0.0, 0.0, 0.2, 0.0, true, b.rl, b.rec));
        assertEquals(RejectReason.ANCHORS_DISABLED, b.a.lastReason());
        assertEquals(ContactAnchors.Station.FLOWER_DOCK, b.a.lastStation());
        // even switched on, M3 has no dock stop to anchor to [VERIFY SHOVEL-v2]
        b.p.flowerDockEnabled = true;
        assertFalse(b.a.process(b.now + DT_NS, Alliance.RED, 0.0, 0.0, 0.2, 0.0, true, b.rl, b.rec));
        assertEquals(RejectReason.ANCHORS_DISABLED, b.a.lastReason());
    }

    @Test
    public void theStartSeedSigmasAreSection76() {
        double[] s = new double[3];
        ContactAnchors.startSigmas(s);
        assertEquals(0.003, s[0], 1e-12);
        assertEquals(0.025, s[1], 1e-12);
        assertEquals(1.5 * DEG, s[2], 1e-12);
    }

    /** Angles in [0, 2 pi). */
    static final class Angles2 {
        static double wrapPositive(double a) {
            double t = a % (2 * Math.PI);
            return t < 0 ? t + 2 * Math.PI : t;
        }
    }
}
