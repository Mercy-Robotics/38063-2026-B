package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap.Shovel;
import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap.Visor;
import org.junit.Test;

/**
 * ClearanceMap: bit decoding, fail-closed neighbors and inputs, and the interim rule CI-1 on the shovel v2 poses
 * (M5-PLAN.md G3 and G4: the GATE pose replaced the visor, so the visor rules CI-2 and CI-3 are gone) [VERIFY SHOVEL-v2].
 */
public class ClearanceMapTest {
    private static final double HOOD_60 = Math.toRadians(60.0);
    /** Interim CI-1 threshold (data/carried.json clearance_interim): the lift soft low 2 mm plus a 3 mm margin. */
    private static final double CI1_LIFT_MAX_MM = 5.0;

    @Test
    public void theGridHasEveryCell() {
        assertEquals(ClearanceMap.LIFT_STEPS * ClearanceMap.TURRET_STEPS * ClearanceMap.HOOD_STEPS
                * Shovel.values().length * Visor.values().length, ClearanceMap.CELLS);
        assertEquals(0, ClearanceMap.cellIndex(0, 0, 0, 0, 0));
        assertEquals(ClearanceMap.CELLS - 1, ClearanceMap.cellIndex(ClearanceMap.LIFT_STEPS - 1,
                ClearanceMap.TURRET_STEPS - 1, ClearanceMap.HOOD_STEPS - 1, Shovel.values().length - 1,
                Visor.values().length - 1));
    }

    @Test
    public void decodedBitsFollowTheInterimRulesInEveryCell() {
        int allowed = 0;
        for (int l = 0; l < ClearanceMap.LIFT_STEPS; l++) {
            double liftMm = (ClearanceMap.LIFT_MIN_M + l * ClearanceMap.LIFT_STEP_M) * 1000.0;
            for (int t = 0; t < ClearanceMap.TURRET_STEPS; t++) {
                for (int h = 0; h < ClearanceMap.HOOD_STEPS; h++) {
                    for (Shovel s : Shovel.values()) {
                        for (Visor v : Visor.values()) {
                            boolean out = s == Shovel.SWEEP || s == Shovel.INSERT || s == Shovel.DRAIN;
                            boolean expect = !(out && liftMm > CI1_LIFT_MAX_MM + 1e-9);
                            boolean got = ClearanceMap.cellAllowed(l, t, h, s.ordinal(), v.ordinal());
                            assertEquals(l + " " + t + " " + h + " " + s + " " + v, expect, got);
                            if (got) {
                                allowed++;
                            }
                        }
                    }
                }
            }
        }
        assertTrue(allowed > 0 && allowed < ClearanceMap.CELLS);
    }

    @Test
    public void ci1ShovelOutOnlyWithTheLiftDown() {
        assertTrue(ClearanceMap.allowed(0.0, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertTrue("on the 5 mm grid point", ClearanceMap.allowed(0.005, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertTrue("within the 2 mm snap of 5 mm",
                ClearanceMap.allowed(0.0065, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertFalse("between grid points fails closed",
                ClearanceMap.allowed(0.0075, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.010, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.150, 0.0, HOOD_60, Shovel.DRAIN, Visor.CLOSED));
        assertTrue(ClearanceMap.allowed(0.150, 0.0, HOOD_60, Shovel.STOW, Visor.CLOSED));
    }

    @Test
    public void ci1HasMarginAtTheLiftsOwnDownPosition() {
        // Review M2: the lift holds at DOWN_MM plus position error; one encoder count is about 0.21 mm.
        double down = QbTuning.Lift.DOWN_MM / 1000.0;
        assertTrue(ClearanceMap.allowed(down, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertTrue("DOWN_MM + 1 mm", ClearanceMap.allowed(down + 0.001, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
        assertTrue("soft low + 3 mm", ClearanceMap.allowed(QbTuning.Lift.SOFT_MIN_MM / 1000.0 + 0.003, 0.0, HOOD_60,
                Shovel.DRAIN, Visor.CLOSED));
    }

    @Test
    public void nanInfiniteAndNullInputsFailClosed() {
        // Review M1: Math.round(NaN) is 0, which would read a NaN lift as the lift on its lower stop.
        double[] bad = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (double b : bad) {
            assertFalse("lift " + b, ClearanceMap.allowed(b, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
            assertFalse("lift " + b + " stowed", ClearanceMap.allowed(b, 0.0, HOOD_60, Shovel.STOW, Visor.CLOSED));
            assertFalse("turret " + b, ClearanceMap.allowed(0.0, b, HOOD_60, Shovel.INSERT, Visor.CLOSED));
            assertFalse("hood " + b, ClearanceMap.allowed(0.0, 0.0, b, Shovel.INSERT, Visor.CLOSED));
        }
        assertFalse(ClearanceMap.allowed(0.0, 0.0, HOOD_60, null, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.0, 0.0, HOOD_60, Shovel.STOW, null));
        assertTrue("the same pose with finite inputs is allowed",
                ClearanceMap.allowed(0.0, 0.0, HOOD_60, Shovel.INSERT, Visor.CLOSED));
    }

    @Test
    public void ci1CoversTheSweepButNotGate() {
        assertTrue(ClearanceMap.allowed(0.0, 0.0, HOOD_60, Shovel.SWEEP, Visor.CLOSED));
        assertFalse("the swing needs the lift down", ClearanceMap.allowed(0.150, 0.0, HOOD_60, Shovel.SWEEP, Visor.CLOSED));
        assertTrue("GATE at any lift height", ClearanceMap.allowed(0.150, 0.0, HOOD_60, Shovel.GATE, Visor.CLOSED));
        assertTrue(ClearanceMap.allowed(0.075, Math.toRadians(-200.0), HOOD_60, Shovel.GATE, Visor.CLOSED));
    }

    @Test
    public void theVisorAxisHasNoRuleLeft() {
        // The v2 GATE pose is the ball gate (M5-PLAN.md G3): no visor value refuses a cell.
        for (Visor v : Visor.values()) {
            assertTrue(v.name(), ClearanceMap.allowed(0.0, 0.0, HOOD_60, Shovel.INSERT, v));
            assertTrue(v.name(), ClearanceMap.allowed(0.150, 0.0, HOOD_60, Shovel.STOW, v));
        }
    }

    @Test
    public void everyTurretAngleIsAllowedAtEveryShovelPoseWithTheLiftDown() {
        // M5-PLAN.md 5.3 "Turret: aim" [VERIFY SHOVEL-v2 against the CAD clearance grid, CG4].
        for (Shovel s : Shovel.values()) {
            for (int t = 0; t < ClearanceMap.TURRET_STEPS; t++) {
                assertTrue(s + " " + t, ClearanceMap.cellAllowed(0, t, 0, s.ordinal(), Visor.CLOSED.ordinal()));
            }
        }
    }

    @Test
    public void offGridValuesAreRefused() {
        assertFalse(ClearanceMap.allowed(-0.01, 0.0, HOOD_60, Shovel.STOW, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.16, 0.0, HOOD_60, Shovel.STOW, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.0, Math.toRadians(201.0), HOOD_60, Shovel.STOW, Visor.CLOSED));
        assertFalse(ClearanceMap.allowed(0.0, 0.0, Math.toRadians(44.0), Shovel.STOW, Visor.CLOSED));
        assertTrue(ClearanceMap.allowed(0.0, Math.toRadians(-200.0), Math.toRadians(80.0), Shovel.STOW,
                Visor.CLOSED));
        assertTrue("between grid points with every neighbor allowed",
                ClearanceMap.allowed(0.055, Math.toRadians(2.5), Math.toRadians(62.5), Shovel.STOW, Visor.CLOSED));
    }

    @Test
    public void thereIsNoFloorPose() {
        // The shovel is for FLOWERs only, never a floor scoop (the user, 2026-12-13).
        for (Shovel s : Shovel.values()) {
            assertFalse(s.name(), s.name().contains("FLOOR") || s.name().contains("SCOOP") || s.name().contains("GROUND")
                    || s.name().contains("PICK"));
        }
    }
}
