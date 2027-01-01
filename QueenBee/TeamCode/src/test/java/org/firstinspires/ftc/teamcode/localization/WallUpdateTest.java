package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

/**
 * Every wall reason alone (SENSOR_TIMEOUT and STUCK included), an accepted update, the
 * innovation median under constant-speed motion, anti-creep, and the +/-30 mm gate with the escape off (L1) and on.
 * The robot faces the red wall (heading pi) with its front sensor 140 mm from it.
 */
public class WallUpdateTest {
    private static final int F = WallSensorInputs.FRONT;
    private static final double X = 0.35 + FieldConfig.FIELD_RAIL_INSET_M;
    private static final double Y = 2.0;

    private static LocFixtures.WallBench bench() {
        return new LocFixtures.WallBench().at(X, Y, Math.PI);
    }

    @Test
    public void anAgreeingWallIsAcceptedAfterTheMedianFills() {
        LocFixtures.WallBench b = bench().truth(X + 0.010, Y, Math.PI);
        assertEquals(RejectReason.TOO_FEW_SAMPLES, b.step(F));
        assertEquals(RejectReason.TOO_FEW_SAMPLES, b.step(F));
        assertEquals(RejectReason.NONE, b.step(F));
        assertTrue(b.recs[F].accepted);
        assertEquals(1, b.applied);
        assertEquals(X + 0.010, b.rl.bestX(), 0.001);
        assertEquals(Y, b.rl.bestY(), 1e-9);
    }

    @Test
    public void eachReasonAlone() {
        LocFixtures.WallBench b = bench();
        b.p.enabled = false;
        assertEquals(RejectReason.WALLS_DISABLED, b.step(F));

        b = bench();
        b.in.connected[F] = false;
        assertEquals(RejectReason.SENSOR_DISCONNECTED, b.step(F));
        b = bench();
        b.ehLost = true; // the Expansion Hub carries RIGHT and REAR
        b.step(F);
        assertEquals(RejectReason.SENSOR_DISCONNECTED, b.w.reason(WallSensorInputs.REAR));
        assertEquals(RejectReason.SENSOR_DISCONNECTED, b.w.reason(WallSensorInputs.RIGHT));

        b = bench();
        b.in.timedOut[F] = true;
        assertEquals(RejectReason.SENSOR_TIMEOUT, b.step(F));

        b = bench();
        b.extraM = -0.12; // 20 mm: under the 50 mm minimum
        assertEquals(RejectReason.OUT_OF_RANGE, b.step(F));

        b = new LocFixtures.WallBench().at(X, Y, Math.PI - 15 * LocFixtures.WallBench.DEG);
        assertEquals(RejectReason.NOT_SQUARE, b.step(F));

        b = new LocFixtures.WallBench().at(1.0, Y, Math.PI);
        assertEquals(RejectReason.NOT_NEAR_WALL, b.step(F));

        b = new LocFixtures.WallBench().at(X, 0.05, Math.PI);
        assertEquals(RejectReason.CONE_HITS_CORNER, b.step(F));

        b = new LocFixtures.WallBench().at(X, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, Math.PI);
        assertEquals(RejectReason.CONE_HITS_FIELD_ELEMENT, b.step(F));

        b = bench();
        b.m.vxMps = -0.5; // toward the wall
        assertEquals(RejectReason.WALL_MOVING_TOO_FAST, b.step(F));
        b = bench();
        b.m.omegaRadPerS = 90 * LocFixtures.WallBench.DEG;
        assertEquals(RejectReason.WALL_MOVING_TOO_FAST, b.step(F));

        b = bench();
        assertEquals(RejectReason.TOO_FEW_SAMPLES, b.step(F));

        b = bench();
        for (int i = 0; i < 6; i++) {
            b.extraM = (i % 2 == 0) ? 0.012 : -0.012;
            b.step(F);
        }
        assertEquals(RejectReason.NOT_STEADY, b.w.reason(F));

        b = bench();
        b.extraM = -0.070; // a ball in the beam
        assertEquals(RejectReason.BLOCKED, b.steps(F, 4));

        b = bench();
        b.extraM = 0.070; // through a gap
        assertEquals(RejectReason.READ_THROUGH, b.steps(F, 4));

        b = bench();
        b.extraM = 0.040;
        assertEquals(RejectReason.OUTSIDE_GATE, b.steps(F, 4));

        b = bench();
        b.u.resetDiagonal(0.001, 0.001, 0.1 * LocFixtures.WallBench.DEG); // floored at 5 mm: S is small
        b.extraM = 0.028;
        assertEquals(RejectReason.INCONSISTENT, b.steps(F, 4));
        assertTrue(b.recs[F].d2 > WallUpdate.CHI2_1);
    }

    @Test
    public void stuckWhenTheRawValueHoldsWhileThePoseMoves() {
        LocFixtures.WallBench b = bench();
        b.step(F);
        double raw = b.in.raw[F];
        RejectReason r = RejectReason.NONE;
        for (int i = 0; i < 40 && r != RejectReason.STUCK; i++) {
            b.believe(X + 0.003 * i, Y, Math.PI);
            b.now += LocFixtures.WallBench.DT_NS;
            b.in.raw[F] = raw;
            b.in.sampleNs[F] = b.now;
            b.rl.beginLoop(0, 0, 0);
            b.w.process(b.in, b.s, false, b.now, b.m, b.oh, b.rl, b.u, b.recs);
            r = b.w.reason(F);
        }
        assertEquals(RejectReason.STUCK, r);
    }

    @Test
    public void theGateHasNoEscapeByDefault() {
        LocFixtures.WallBench b = bench();
        b.extraM = 0.040;
        for (int i = 0; i < 200; i++) {
            assertTrue(b.step(F) == RejectReason.OUTSIDE_GATE || b.w.reason(F) == RejectReason.TOO_FEW_SAMPLES);
        }
        assertEquals(0L, b.w.escapes());
        assertEquals(X, b.rl.bestX(), 1e-12);
    }

    @Test
    public void theEscapeWhenSwitchedOnTakesAgreeingMediansOverHalfASecond() {
        LocFixtures.WallBench b = bench();
        b.p.escapeEnabled = true;
        b.extraM = 0.040;
        int i = 0;
        while (b.w.escapes() == 0 && i < 100) {
            b.step(F);
            i++;
        }
        assertEquals(1L, b.w.escapes());
        assertTrue("loops " + i, i * 0.02 >= b.p.escapeSpanS);
        assertTrue(b.rl.bestX() > X + 0.02);
    }

    @Test
    public void theInnovationMedianIgnoresConstantSpeedMotion() {
        // driving at the wall at 0.2 m/s with 30 ms sensor latency: each sample is compared with the pose at its own time
        LocFixtures.WallBench b = new LocFixtures.WallBench();
        b.s.setLatencyS(0.030);
        b.m.vyMps = 0.0;
        b.m.vxMps = -0.2;
        double x = 0.45 + FieldConfig.FIELD_RAIL_INSET_M;
        b.at(x, Y, Math.PI);
        b.rl.beginLoop(x, Y, Math.PI);
        b.rl.seed(x, Y, Math.PI);
        int accepted = 0;
        for (int i = 0; i < 25; i++) {
            b.now += LocFixtures.WallBench.DT_NS;
            x -= 0.2 * 0.02;
            b.oh.push(b.now, x, Y, Math.PI);
            b.rl.beginLoop(x, Y, Math.PI);
            double rAtSample = b.geo.predictedReadingM(F, x + 0.2 * 0.030, Y, Math.PI); // the truth 30 ms ago
            b.in.raw[F] = rAtSample * 1000.0;
            b.in.fresh[F] = true;
            b.in.sampleNs[F] = b.now;
            b.w.process(b.in, b.s, false, b.now, b.m, b.oh, b.rl, b.u, b.recs);
            assertTrue(b.w.reason(F) != RejectReason.NOT_STEADY);
            if (b.recs[F].accepted) {
                accepted++;
                assertEquals(0.0, b.recs[F].nu, 0.001);
            }
        }
        assertTrue(accepted > 0);
        assertEquals(x, b.rl.bestX(), 0.001);
    }

    @Test
    public void antiCreepAStillRobotGetsOneUpdatePerFace() {
        LocFixtures.WallBench b = bench().truth(X + 0.005, Y, Math.PI);
        b.m.vyMps = 0.0;
        b.steps(F, 3);
        assertTrue(b.recs[F].accepted);
        assertEquals(RejectReason.STILL_REPEAT, b.steps(F, 10));
        b.m.vyMps = 0.05; // moving again re-arms it
        assertEquals(RejectReason.NONE, b.step(F));
    }

    @Test
    public void aSensorHeldAtFullScaleIsNotStuck() {
        LocFixtures.WallBench b = new LocFixtures.WallBench().at(2.5, Y, Math.PI);
        b.p.stuckMoveM = 0.005;
        for (int i = 0; i < 40; i++) {
            b.believe(2.5 - 0.003 * i, Y, Math.PI);
            b.now += LocFixtures.WallBench.DT_NS;
            b.in.raw[F] = 2000.0;
            b.in.fresh[F] = true;
            b.in.sampleNs[F] = b.now;
            b.rl.beginLoop(0, 0, 0);
            b.w.process(b.in, b.s, false, b.now, b.m, b.oh, b.rl, b.u, b.recs);
            assertTrue("past full scale", b.w.reason(F) != RejectReason.STUCK);
        }
    }
}
