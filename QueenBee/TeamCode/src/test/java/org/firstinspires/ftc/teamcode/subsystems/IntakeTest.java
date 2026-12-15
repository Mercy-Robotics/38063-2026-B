package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;
import org.junit.Test;

/**
 * Intake (M5-PLAN.md 1.1 SUPER row; moves the IntakeLogicTest sensor cases): a Kinetic ROLLER, the S3 corner-pocket
 * band (UNKNOWN on a bad read, which the shovel's pocket interlock treats as not empty), no visor command (the shovel's
 * GATE pose is the ball gate now).
 */
public class IntakeTest {
    @Test
    public void itIsAKineticRollerThroughThePort() {
        CountingKineticPort port = new CountingKineticPort();
        Intake i = Intake.create(port);
        assertEquals(1, port.mechanismControls);
        assertEquals(KineticMechanismControl.Type.ROLLER, i.control().type());
    }

    @Test
    public void theS3BandReadsThePocket() {
        Intake i = new Intake(null);
        IntakeInputs in = new IntakeInputs();
        assertEquals(Intake.Pocket.UNKNOWN, i.pocket());
        in.connected = true;
        in.s3V = (i.s3BallLowV + i.s3BallHighV) / 2.0;
        i.read(in);
        assertEquals(Intake.Pocket.HELD, i.pocket());
        in.s3V = i.s3BallLowV / 2.0;
        i.read(in);
        assertEquals(Intake.Pocket.EMPTY, i.pocket());
        in.s3V = i.s3BallHighV + 1.0;
        i.read(in);
        assertEquals(Intake.Pocket.EMPTY, i.pocket());
        in.s3V = Double.NaN;
        i.read(in);
        assertEquals(Intake.Pocket.UNKNOWN, i.pocket());
        in.s3V = 0.5;
        in.connected = false;
        i.read(in);
        assertEquals(Intake.Pocket.UNKNOWN, i.pocket());
    }

    @Test
    public void theRollerPassesPowerAndNeverTheVisor() {
        Intake i = new Intake(null);
        IntakeInputs in = new IntakeInputs();
        IntakeOutputs out = new IntakeOutputs();
        i.apply(in, -0.4, 12.0, 0.02, out);
        assertEquals(-0.4, out.rollerPower, 1e-12);
        assertFalse(out.visorCommanded);
        i.apply(in, Double.NaN, 12.0, 0.02, out);
        assertEquals(0.0, out.rollerPower, 0.0);
    }
}
