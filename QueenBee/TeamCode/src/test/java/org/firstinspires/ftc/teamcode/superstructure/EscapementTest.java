package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.junit.Test;

/**
 * Escapement (the approved CAD of 2026-12-20, option B: the pads on their own Axon MINI MK2 through SPM 4, CH servo 4):
 * the commands 0.5 deg inside each stop (open 0.5 deg, clamped 12.3 deg against the 0 and 12.81 deg stops), the Axon
 * map through its programmed range ({@code subsystems.Indexer}), the clamp before the gate opens and the release after
 * it shuts, and the safe state: OPEN at INIT, nothing sent in INIT or after a stop. {@code FireMachineTest} covers the
 * order around a real gate turn.
 */
public class EscapementTest {
    private static final double DT = 0.01;

    @Test
    public void theStartValuesMatchQbTuning() {
        Escapement e = new Escapement();
        assertEquals(Math.toRadians(QbTuning.Escapement.OPEN_DEG), e.openRad, 1e-12);
        assertEquals(Math.toRadians(QbTuning.Escapement.CLAMPED_DEG), e.clampedRad, 1e-12);
        assertEquals(QbTuning.Escapement.CLAMP_SETTLE_S, e.clampSettleS, 0.0);
        assertEquals(QbTuning.Escapement.RELEASE_DELAY_S, e.releaseDelayS, 0.0);
        Indexer x = new Indexer(null);
        assertEquals(QbTuning.Escapement.SERVO_DEG_PER_UNIT, x.escServoDegPerUnit, 0.0);
        assertEquals(QbTuning.Escapement.OPEN_STOP_SERVO_POS, x.escOpenStopServoPos, 0.0);
        assertEquals(QbTuning.Escapement.SERVO_SIGN, x.escServoSign, 0.0);
    }

    @Test
    public void theCommandsSitHalfADegreeInsideTheCadStops() {
        assertEquals(0.5, QbTuning.Escapement.OPEN_DEG, 0.0);
        assertEquals(12.3, QbTuning.Escapement.CLAMPED_DEG, 0.0);
        assertEquals(12.81, QbTuning.Escapement.CLAMPED_STOP_DEG, 0.0);
        assertEquals(QbTuning.Escapement.OPEN_STOP_DEG + QbTuning.Escapement.STOP_MARGIN_DEG,
                QbTuning.Escapement.OPEN_DEG, 1e-12);
        assertTrue(QbTuning.Escapement.CLAMPED_DEG
                <= QbTuning.Escapement.CLAMPED_STOP_DEG - QbTuning.Escapement.STOP_MARGIN_DEG + 1e-12);
        Escapement e = new Escapement();
        assertEquals(Math.toRadians(0.5), e.commandRad(), 1e-12);
        e.clampedRad = Math.toRadians(30.0); // a bad tune never reaches the clamped stop
        e.update(0.0, true, true);
        e.update(1.0, true, true);
        assertTrue(e.clamped());
        assertEquals(Math.toRadians(12.31), e.commandRad(), 1e-12);
        e.openRad = Math.toRadians(-2.0); // nor the open stop
        e.update(1.01, false, true);
        assertEquals(Math.toRadians(0.5), e.commandRad(), 1e-12);
    }

    @Test
    public void degreesMapThroughTheAxonRange() {
        Indexer x = new Indexer(null);
        x.escOpenStopServoPos = 0.5;
        x.escServoDegPerUnit = 355.0;
        x.escServoSign = 1.0;
        assertEquals(0.5 + 0.5 / 355.0, x.escapementServoPos(0.5), 1e-12);
        assertEquals(0.5 + 12.3 / 355.0, x.escapementServoPos(12.3), 1e-12);
        IndexerOutputs out = new IndexerOutputs();
        x.applyEscapement(Math.toRadians(12.3), out);
        assertTrue(out.escapementCommanded);
        assertEquals(0.534648, out.escapementPos, 1e-6);
        x.escServoSign = -1.0;
        assertEquals(0.5 - 12.3 / 355.0, x.escapementServoPos(12.3), 1e-12);
        x.escOpenStopServoPos = 0.02;
        assertEquals("clamped to the servo range", 0.0, x.escapementServoPos(12.3), 0.0);
        x.applyEscapement(Double.NaN, out);
        assertFalse("a non-finite angle sends nothing", out.escapementCommanded);
    }

    @Test
    public void itClampsBeforeAndReleasesAfter() {
        Escapement e = new Escapement();
        e.clampSettleS = 0.05;
        e.releaseDelayS = 0.03;
        double t = 0.0;
        e.update(t, true, true);
        assertEquals(Escapement.State.CLAMPING, e.state());
        assertFalse(e.clamped());
        while (!e.clamped()) {
            t += DT;
            e.update(t, true, true);
        }
        assertEquals(0.05, t, 1e-9);
        // the gate turns (not shut): clamped even with no ask
        for (int k = 0; k < 10; k++) {
            t += DT;
            e.update(t, false, false);
            assertTrue(e.clamped());
        }
        // the gate shuts: the clamp holds through the release delay, then the pads open, even if a shot is still asked
        t += DT;
        e.update(t, true, true);
        assertEquals(Escapement.State.RELEASING, e.state());
        assertEquals(e.clampedRad, e.commandRad(), 1e-12);
        double shut = t;
        while (!e.open()) {
            t += DT;
            e.update(t, true, true);
        }
        assertEquals(0.03, t - shut, 1e-9);
        assertEquals(e.openRad, e.commandRad(), 1e-12);
        // the next ball staged: a fresh clamp, with its full settle time
        t += DT;
        e.update(t, true, true);
        assertEquals(Escapement.State.CLAMPING, e.state());
    }

    @Test
    public void anAskDroppedBeforeATurnOpensAtOnce() {
        Escapement e = new Escapement();
        e.clampSettleS = 0.05;
        e.update(0.0, true, true);
        e.update(0.06, true, true);
        assertTrue(e.clamped());
        e.update(0.07, false, true);
        assertTrue("no turn, nothing to wait for", e.open());
        e.update(0.08, true, true);
        assertEquals("a new ask settles again", Escapement.State.CLAMPING, e.state());
    }

    @Test
    public void resetOpensAndTheSafeOutputSendsNothing() {
        Escapement e = new Escapement();
        e.update(0.0, true, true);
        e.update(1.0, true, true);
        assertTrue(e.clamped());
        e.reset();
        assertTrue(e.open());
        IndexerOutputs out = new IndexerOutputs();
        out.escapementCommanded = true;
        out.safe();
        assertFalse(out.escapementCommanded);
    }

    @Test
    public void initSendsNothingRunningSendsOpenAndAStopSendsNothing() {
        SuperRig r = new SuperRig();
        for (int k = 0; k < 5; k++) {
            r.loop();
            assertFalse("INIT moves nothing", r.out.indexer.escapementCommanded);
        }
        assertTrue(r.sup.escapement.open());
        r.startTeleOp();
        for (int k = 0; k < 5; k++) {
            r.loop();
        }
        assertTrue(r.out.indexer.escapementCommanded);
        assertEquals(r.sup.mech.indexer.escapementServoPos(QbTuning.Escapement.OPEN_DEG), r.out.indexer.escapementPos,
                1e-12);
        r.req.ask(Goal.IDLE, Requests.Source.RULE);
        r.loop();
        assertFalse("a stop sends nothing", r.out.indexer.escapementCommanded);
    }
}
