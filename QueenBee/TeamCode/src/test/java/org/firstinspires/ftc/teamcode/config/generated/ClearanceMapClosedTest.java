package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap.Shovel;
import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap.Visor;
import org.firstinspires.ftc.teamcode.superstructure.ShovelPose;
import org.junit.Test;

/**
 * M5-PLAN.md 1.1 {@code ClearanceMapClosedTest} on the regenerated map (the shovel v2 poses, G4) [VERIFY SHOVEL-v2]:
 * the superstructure's {@link ShovelPose} axis is exactly the generated {@link Shovel} axis, the map is closed (every
 * cell decided; off the grid refused), and it fails closed between grid points: a value between an allowed and a
 * forbidden grid point is refused on every axis and at every pose.
 */
public class ClearanceMapClosedTest {
    private static final double HOOD_60 = Math.toRadians(60.0);

    @Test
    public void theShovelPoseAxisIsTheGeneratedOne() {
        assertEquals(Shovel.values().length, ShovelPose.values().length);
        for (ShovelPose p : ShovelPose.values()) {
            assertSame(Shovel.values()[p.ordinal()], p.clearance());
            assertEquals(p.name(), p.clearance().name());
        }
        assertEquals("STOW, GATE, SWEEP, INSERT, DRAIN", names(Shovel.values()));
    }

    @Test
    public void offTheGridIsRefused() {
        int s = Shovel.STOW.ordinal();
        int v = Visor.CLOSED.ordinal();
        assertFalse(ClearanceMap.cellAllowed(-1, 0, 0, s, v));
        assertFalse(ClearanceMap.cellAllowed(ClearanceMap.LIFT_STEPS, 0, 0, s, v));
        assertFalse(ClearanceMap.cellAllowed(0, ClearanceMap.TURRET_STEPS, 0, s, v));
        assertFalse(ClearanceMap.cellAllowed(0, 0, ClearanceMap.HOOD_STEPS, s, v));
        assertFalse(ClearanceMap.cellAllowed(0, 0, 0, Shovel.values().length, v));
        assertFalse(ClearanceMap.cellAllowed(0, 0, 0, s, Visor.values().length));
        double liftTop = ClearanceMap.LIFT_MIN_M + (ClearanceMap.LIFT_STEPS - 1) * ClearanceMap.LIFT_STEP_M;
        assertFalse("past the top lift grid point", ClearanceMap.allowed(liftTop + 0.01, 0.0, HOOD_60, Shovel.STOW,
                Visor.CLOSED));
        assertFalse("under the bottom", ClearanceMap.allowed(ClearanceMap.LIFT_MIN_M - 0.01, 0.0, HOOD_60, Shovel.STOW,
                Visor.CLOSED));
    }

    @Test
    public void everyLiftBoundaryFailsClosedAtEveryPoseAndTurretAngle() {
        int boundaries = 0;
        for (Shovel s : Shovel.values()) {
            for (int t = 0; t < ClearanceMap.TURRET_STEPS; t += 8) {
                double turret = Math.toRadians(ClearanceMap.TURRET_MIN_DEG + t * ClearanceMap.TURRET_STEP_DEG);
                for (int l = 0; l + 1 < ClearanceMap.LIFT_STEPS; l++) {
                    boolean a = ClearanceMap.cellAllowed(l, t, 2, s.ordinal(), Visor.CLOSED.ordinal());
                    boolean b = ClearanceMap.cellAllowed(l + 1, t, 2, s.ordinal(), Visor.CLOSED.ordinal());
                    double mid = ClearanceMap.LIFT_MIN_M + (l + 0.5) * ClearanceMap.LIFT_STEP_M;
                    double hood = Math.toRadians(ClearanceMap.HOOD_MIN_DEG + 2 * ClearanceMap.HOOD_STEP_DEG);
                    boolean got = ClearanceMap.allowed(mid, turret, hood, s, Visor.CLOSED);
                    assertEquals(s + " lift " + l + "-" + (l + 1) + " turret " + t, a && b, got);
                    if (a != b) {
                        boundaries++;
                    }
                }
            }
        }
        assertTrue("CI-1 makes a lift boundary on SWEEP, INSERT, and DRAIN: " + boundaries, boundaries > 0);
    }

    @Test
    public void ci1IsTheOnlyRuleAndCoversExactlyTheOutPoses() {
        // With the lift at its top grid point only the poses out of STOW and GATE are refused, at every turret and
        // hood grid point and every visor value (no visor rule is left, G3; no turret rule, G4).
        int top = ClearanceMap.LIFT_STEPS - 1;
        for (Shovel s : Shovel.values()) {
            boolean out = ShovelPose.values()[s.ordinal()].isOut();
            for (int t = 0; t < ClearanceMap.TURRET_STEPS; t++) {
                for (int h = 0; h < ClearanceMap.HOOD_STEPS; h++) {
                    for (Visor v : Visor.values()) {
                        assertEquals(s + " " + t + " " + h + " " + v, !out,
                                ClearanceMap.cellAllowed(top, t, h, s.ordinal(), v.ordinal()));
                        assertTrue(ClearanceMap.cellAllowed(0, t, h, s.ordinal(), v.ordinal()));
                    }
                }
            }
        }
    }

    @Test
    public void theStatusStaysChangingUntilTheCadGrid() {
        assertEquals("CHANGING", ClearanceMap.STATUS);
    }

    private static String names(Shovel[] a) {
        StringBuilder sb = new StringBuilder();
        for (Shovel s : a) {
            if (sb.length() > 0) {
                sb.append(", ");
            }
            sb.append(s.name());
        }
        return sb.toString();
    }
}
