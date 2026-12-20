package org.firstinspires.ftc.teamcode.check;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Test;

/**
 * QB Shovel Tuning (M5-PLAN.md 1.1 SUPER row; shovel v2 spec 8.3, PROVISIONAL [VERIFY SHOVEL-v2]): A toggles STOW and
 * INSERT (seat, reference, then limp), Y drains at the tuned angle measured from the INSERT reference, D-pad up and down
 * step the drain angle in TUNE_STEP_DEG (0.25 deg) clamped to DRAIN_LOW_DEG and DRAIN_HIGH_DEG; every move times out
 * into FAULT (limp); the one-button stop limps the shovel.
 */
public class ShovelTuningProgramTest {
    private static final double DT = 0.02;
    private final Shovel shovel = new Shovel();
    private final GamepadInputs g = new GamepadInputs();
    private final ShovelInputs in = new ShovelInputs();
    private final ShovelOutputs out = new ShovelOutputs();
    private ShovelTuningProgram p;
    private double t;
    private double servoDeg;
    private boolean stuck;

    private ShovelTuningProgram make() {
        shovel.fbVAtStow = 0.5;
        shovel.fbVAtInsert = 2.5;
        return new ShovelTuningProgram(shovel, QbTuning.Shovel.DRAIN_DEG, QbTuning.Shovel.DRAIN_LOW_DEG,
                QbTuning.Shovel.DRAIN_HIGH_DEG, QbTuning.Shovel.TUNE_STEP_DEG, shovel.stowAlphaDeg,
                shovel.insertAlphaDeg, QbTuning.Shovel.SEAT_STILL_S, QbTuning.Shovel.SEAT_STILL_BAND_DEG,
                QbTuning.Shovel.MOVE_TIMEOUT_S);
    }

    /** A servo at 300 deg/s toward its command; limp leaves it where it is. */
    private void loop(int buttons) {
        g.buttons[0] = buttons;
        in.connected = true;
        double span = shovel.insertServoDeg();
        in.feedbackV[0] = shovel.fbVAtStow + servoDeg / span * (shovel.fbVAtInsert - shovel.fbVAtStow);
        p.update(g, in, t += DT, DT);
        shovel.apply(out);
        if (out.commanded && out.pwmEnabled && !stuck) {
            double d = shovel.commandServoDeg() - servoDeg;
            servoDeg += Math.max(-6.0, Math.min(6.0, d));
        }
    }

    private void run(int loops) {
        for (int k = 0; k < loops; k++) {
            loop(0);
        }
    }

    @Test
    public void aSeatsAtInsertThenLimps() {
        p = make();
        loop(GamepadInputs.A);
        assertEquals(ShovelTuningProgram.Phase.TO_INSERT, p.phase());
        run(150);
        assertEquals(ShovelTuningProgram.Phase.SEATED, p.phase());
        assertTrue(p.atInsert());
        assertFalse(out.pwmEnabled);
        assertEquals(shovel.insertServoDeg(), shovel.insertReferenceServoDeg(), 0.5);
        loop(GamepadInputs.A);
        assertEquals(ShovelTuningProgram.Phase.TO_STOW, p.phase());
        run(150);
        assertEquals(ShovelTuningProgram.Phase.IDLE, p.phase());
        assertFalse(p.atInsert());
        assertFalse(out.pwmEnabled);
    }

    @Test
    public void yDrainsFromTheInsertReference() {
        p = make();
        loop(GamepadInputs.Y);
        assertEquals("no DRAIN before INSERT is seated", ShovelTuningProgram.Phase.IDLE, p.phase());
        loop(GamepadInputs.A);
        run(150);
        loop(GamepadInputs.Y);
        assertEquals(ShovelTuningProgram.Phase.DRAIN, p.phase());
        assertEquals(shovel.drainServoDeg(p.drainAlphaDeg()), shovel.commandServoDeg(), 1e-9);
        assertTrue(out.pwmEnabled);
    }

    @Test
    public void theDrainStepsAQuarterDegreeAndIsClamped() {
        p = make();
        assertEquals(0.25, QbTuning.Shovel.TUNE_STEP_DEG, 0.0);
        double start = p.drainAlphaDeg();
        // one step down from the default (spec 2.7: the high setpoint 9.2 is under a full step above the default 9.0)
        loop(GamepadInputs.DPAD_DOWN);
        loop(0);
        assertEquals(start - 0.25, p.drainAlphaDeg(), 1e-12);
        for (int k = 0; k < 40; k++) {
            loop(GamepadInputs.DPAD_UP);
            loop(0);
        }
        assertEquals(QbTuning.Shovel.DRAIN_HIGH_DEG, p.drainAlphaDeg(), 1e-12);
        for (int k = 0; k < 40; k++) {
            loop(GamepadInputs.DPAD_DOWN);
            loop(0);
        }
        assertEquals(QbTuning.Shovel.DRAIN_LOW_DEG, p.drainAlphaDeg(), 1e-12);
        assertEquals(QbTuning.Shovel.DRAIN_LOW_DEG, p.clampDrain(-100.0), 0.0);
    }

    @Test
    public void aStuckShovelFaultsLimp() {
        p = make();
        stuck = true;
        servoDeg = 40.0;
        loop(GamepadInputs.A);
        // moving: the feedback changes each loop, so the seat never comes; the timeout ends it
        int loops = 0;
        while (p.phase() == ShovelTuningProgram.Phase.TO_INSERT && loops < 1000) {
            servoDeg += (loops % 2 == 0 ? 1.0 : -1.0);
            loop(0);
            loops++;
        }
        assertEquals(ShovelTuningProgram.Phase.FAULT, p.phase());
        assertEquals(2.0 * QbTuning.Shovel.MOVE_TIMEOUT_S, loops * DT, 2 * DT);
        assertFalse(out.pwmEnabled);
        loop(GamepadInputs.A);
        assertEquals(ShovelTuningProgram.Phase.IDLE, p.phase());
    }

    @Test
    public void anUndeclaredButtonStopsLimp() {
        p = make();
        loop(GamepadInputs.A);
        loop(GamepadInputs.B);
        assertEquals(ShovelTuningProgram.Phase.STOPPED, p.phase());
        assertFalse(out.pwmEnabled);
    }
}
