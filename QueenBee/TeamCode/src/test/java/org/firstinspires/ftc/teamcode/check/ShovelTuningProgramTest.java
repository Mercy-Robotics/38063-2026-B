package org.firstinspires.ftc.teamcode.check;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Test;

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
        shovel.stowServoPos = 0.93; // measured
        shovel.fbVAtStow = 0.5;
        shovel.fbVAtInsert = 2.5;
        return new ShovelTuningProgram(shovel, QbTuning.Shovel.DRAIN_DEG, 8.5,
                9.2, 0.25, shovel.stowAlphaDeg,
                shovel.insertAlphaDeg, 0.15, 0.3,
                1.0);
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

    /** Where a command would send the servo is unknown until STOW_SERVO_POS is measured. */
    @Test
    public void nothingPowersTheServoUntilStowIsMeasured() {
        p = make();
        shovel.stowServoPos = HealthReport.PLACEHOLDER_SHOVEL_STOW_SERVO_POS;
        for (int b : new int[] {GamepadInputs.A, GamepadInputs.Y, GamepadInputs.A}) {
            loop(b);
            assertFalse("key " + b, out.commanded && out.pwmEnabled);
            loop(0);
            assertFalse("after key " + b, out.commanded && out.pwmEnabled);
            assertEquals(ShovelTuningProgram.Phase.IDLE, p.phase());
        }
        shovel.stowServoPos = 0.93;
        loop(GamepadInputs.A);
        assertEquals(ShovelTuningProgram.Phase.TO_INSERT, p.phase());
        assertTrue(out.commanded && out.pwmEnabled);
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
        double start = p.drainAlphaDeg();
        // The high setpoint is under a full step above the default.
        loop(GamepadInputs.DPAD_DOWN);
        loop(0);
        assertEquals(start - 0.25, p.drainAlphaDeg(), 1e-12);
        for (int k = 0; k < 40; k++) {
            loop(GamepadInputs.DPAD_UP);
            loop(0);
        }
        assertEquals(9.2, p.drainAlphaDeg(), 1e-12);
        for (int k = 0; k < 40; k++) {
            loop(GamepadInputs.DPAD_DOWN);
            loop(0);
        }
        assertEquals(8.5, p.drainAlphaDeg(), 1e-12);
    }

    @Test
    public void aStuckShovelFaultsLimp() {
        p = make();
        stuck = true;
        servoDeg = 40.0;
        loop(GamepadInputs.A);
        // The feedback changes each loop, so the seat never comes and the timeout ends it.
        int loops = 0;
        while (p.phase() == ShovelTuningProgram.Phase.TO_INSERT && loops < 1000) {
            servoDeg += (loops % 2 == 0 ? 1.0 : -1.0);
            loop(0);
            loops++;
        }
        assertEquals(ShovelTuningProgram.Phase.FAULT, p.phase());
        assertEquals(2.0 * 1.0, loops * DT, 2 * DT);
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
