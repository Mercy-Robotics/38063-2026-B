package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Flower;
import org.firstinspires.ftc.teamcode.config.QbTuning.Hood;
import org.firstinspires.ftc.teamcode.config.QbTuning.Indexer;
import org.firstinspires.ftc.teamcode.config.QbTuning.Visor;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/** Rule 20: soft limits on the hood, visor, FLOWER swing, FLOWER bolt, and gate. A bad tune can never reach a hard stop. */
public class SoftLimitsTest {
    @Test
    public void hoodShotsStayInsideTheStops() {
        assertEquals(Hood.SOFT_MIN_DEG, SoftLimits.hoodShotDeg(40.0), 1e-9);
        assertEquals(Hood.SOFT_MAX_DEG, SoftLimits.hoodShotDeg(85.0), 1e-9);
        assertEquals(60.0, SoftLimits.hoodShotDeg(60.0), 1e-9);
        assertTrue(Hood.SOFT_MIN_DEG > Hood.MIN_DEG && Hood.SOFT_MAX_DEG < Hood.MAX_DEG);
        // The one exception: stow seats on the 80 deg stop (R103).
        assertEquals(Hood.STOW_DEG, SoftLimits.hoodCommandDeg(Hood.STOW_DEG), 1e-9);
        assertEquals(Hood.STOW_DEG, SoftLimits.hoodCommandDeg(95.0), 1e-9);
        assertEquals(Hood.STOW_DEG, SoftLimits.hoodCommandDeg(Double.NaN), 1e-9);
        assertEquals(Hood.SOFT_MAX_DEG, SoftLimits.hoodCommandDeg(79.9), 1e-9);
        assertEquals(Hood.SOFT_MIN_DEG, SoftLimits.hoodCommandDeg(30.0), 1e-9);
    }

    /**
     * The physics solver (M4) works inside the same hood soft limits: its hood range is {@code QbConfig.Hood.SOFT_*_RAD},
     * the tuning's {@code SOFT_MIN_DEG}/{@code SOFT_MAX_DEG} alias those, so every hood command it gives passes
     * {@link SoftLimits#hoodShotDeg} unchanged. {@code shot/MovingShotFeasibilityTest} checks that a shot needing a hood
     * past either limit is refused ({@code HOOD_LIMIT_LOW}/{@code HOOD_LIMIT_HIGH}) rather than clamped.
     */
    @Test
    public void shotSolverUsesTheHoodSoftLimits() {
        assertEquals(Math.toRadians(Hood.SOFT_MIN_DEG), QbConfig.Hood.SOFT_LOW_RAD, 1e-9);
        assertEquals(Math.toRadians(Hood.SOFT_MAX_DEG), QbConfig.Hood.SOFT_HIGH_RAD, 1e-9);
        for (double deg = Hood.SOFT_MIN_DEG; deg <= Hood.SOFT_MAX_DEG; deg += 0.5) {
            assertEquals(deg, SoftLimits.hoodShotDeg(deg), 1e-9);
        }
    }

    @Test
    public void visorPositionsAreClamped() {
        assertEquals(Visor.VISOR_MAX_POS, SoftLimits.visorPos(1.0), 1e-9);
        assertEquals(Visor.VISOR_MIN_POS, SoftLimits.visorPos(0.0), 1e-9);
        assertEquals(Visor.CLOSED_POS, SoftLimits.visorPos(Double.NaN), 1e-9);
        // The design positions sit inside the limits, so the clamp leaves them alone.
        assertEquals(Visor.CLOSED_POS, SoftLimits.visorPos(Visor.CLOSED_POS), 1e-9);
        assertEquals(Visor.FLOWER_POS, SoftLimits.visorPos(Visor.FLOWER_POS), 1e-9);
        assertEquals(Visor.OPEN_POS, SoftLimits.visorPos(Visor.OPEN_POS), 1e-9);
    }

    @Test
    public void flowerSwingAllowsOnlyTheSmallFarStopPreload() {
        double lo = Flower.FAR_STOP_DEG - Flower.MAX_PRELOAD_DEG;
        assertEquals(lo, SoftLimits.flowerSwingDeg(-5.0), 1e-9);
        assertEquals(Flower.FAR_STOP_CMD_DEG, SoftLimits.flowerSwingDeg(Flower.FAR_STOP_CMD_DEG), 1e-9);
        assertEquals(Flower.STOW_DEG, SoftLimits.flowerSwingDeg(50.0), 1e-9);
        assertEquals(Flower.STOW_DEG, SoftLimits.flowerSwingDeg(Double.NaN), 1e-9);
        assertEquals(Flower.PULL_END_DEG, SoftLimits.flowerSwingDeg(Flower.PULL_END_DEG), 1e-9);
        double saved = Flower.FAR_STOP_CMD_DEG;
        try {
            Flower.FAR_STOP_CMD_DEG = -3.0;  // a bad tune
            assertEquals(lo, SoftLimits.flowerSwingDeg(Flower.FAR_STOP_CMD_DEG), 1e-9);
        } finally {
            Flower.FAR_STOP_CMD_DEG = saved;
        }
    }

    @Test
    public void boltAndGatePositionsAreClamped() {
        assertEquals(Flower.BOLT_MIN_POS, SoftLimits.boltPos(0.0), 1e-9);
        assertEquals(Flower.BOLT_MAX_POS, SoftLimits.boltPos(1.0), 1e-9);
        assertEquals(Flower.BOLT_IN_POS, SoftLimits.boltPos(Flower.BOLT_IN_POS), 1e-9);
        assertEquals(Flower.BOLT_OUT_POS, SoftLimits.boltPos(Flower.BOLT_OUT_POS), 1e-9);
        assertEquals(Flower.POST_UP_POS, SoftLimits.boltPos(Flower.POST_UP_POS), 1e-9);
        assertEquals(Indexer.GATE_MIN_POS, SoftLimits.gatePos(-1.0), 1e-9);
        assertEquals(Indexer.GATE_MAX_POS, SoftLimits.gatePos(1.0), 1e-9);
        assertEquals(Indexer.GATE_CLOSED_POS, SoftLimits.gatePos(Indexer.GATE_CLOSED_POS), 1e-9);
        assertEquals(Indexer.GATE_OPEN_POS, SoftLimits.gatePos(Indexer.GATE_OPEN_POS), 1e-9);
        assertEquals(Indexer.GATE_CLOSED_POS, SoftLimits.gatePos(Double.NaN), 1e-9);
    }
}
