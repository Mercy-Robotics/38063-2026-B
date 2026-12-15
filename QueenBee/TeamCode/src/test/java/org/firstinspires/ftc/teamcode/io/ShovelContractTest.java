package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/**
 * M1-PLAN.md 3.3: the FLOWER shovel v2 contract. {@code commanded = false} (the safe default) sends nothing; the Inputs
 * round-trip; a second channel is ignored when {@code channels} is 1. FLOWER only, never a floor scoop.
 */
public class ShovelContractTest {
    @Test
    public void notCommandedSendsNothing() {
        ShovelOutputs out = new ShovelOutputs();
        assertFalse("the default is not commanded", out.commanded);
        out.positionCmd = 0.7;
        assertEquals(0, ShovelIO.channelsToSend(out, 2));
        out.commanded = true;
        assertEquals(2, ShovelIO.channelsToSend(out, 2));
        out.safe();
        assertFalse(out.commanded);
        assertEquals(0, ShovelIO.channelsToSend(out, 2));
    }

    @Test
    public void aNonFiniteCommandIsNeverSent() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = Double.NaN;
        assertEquals(0, ShovelIO.channelsToSend(out, 1));
        out.positionCmd = Double.POSITIVE_INFINITY;
        assertEquals(0, ShovelIO.channelsToSend(out, 1));
    }

    @Test
    public void aSecondChannelIsIgnoredOnAOneChannelShovel() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = 0.3;
        assertEquals(1, ShovelIO.channelsToSend(out, 1));
        assertEquals("never more than two", 2, ShovelIO.channelsToSend(out, 5));
        assertEquals("a bad count still drives one", 1, ShovelIO.channelsToSend(out, 0));

        ShovelInputs in = new ShovelInputs();
        in.channels = 1;
        in.feedbackV[0] = 1.2;
        in.feedbackV[1] = 2.9;
        assertTrue(Double.isNaN(in.feedback(1)));
        assertEquals(1.2, in.feedback(0), 0.0);
        in.maskUnusedChannels();
        assertTrue(Double.isNaN(in.feedbackV[1]));
        assertEquals(1.2, in.feedbackV[0], 0.0);
    }

    @Test
    public void inputsAndOutputsRoundTrip() {
        ShovelInputs in = new ShovelInputs();
        in.channels = 2;
        in.feedbackV[0] = 0.125;
        in.feedbackV[1] = 3.0625;
        in.connected = true;
        in.sampleNs = 123456789012L;
        LogRecord r = new LogRecord();
        r.clear();
        in.write(r);
        r.flip();
        ShovelInputs back = new ShovelInputs();
        back.read(r);
        assertEquals(2, back.channels);
        assertEquals(0.125, back.feedbackV[0], 0.0);
        assertEquals(3.0625, back.feedbackV[1], 0.0);
        assertTrue(back.connected);
        assertEquals(123456789012L, back.sampleNs);

        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = 0.4375;
        r.clear();
        out.write(r);
        r.flip();
        ShovelOutputs outBack = new ShovelOutputs();
        outBack.read(r);
        assertTrue(outBack.commanded);
        assertEquals(0.4375, outBack.positionCmd, 0.0);
    }

    /** M5-PLAN.md 3.3 and G19 (SHOVEL-SPEC-v2 8.1, F6; R203) [VERIFY SHOVEL-v2]: limp sends no position on any channel. */
    @Test
    public void limpSendsNoPosition() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = 0.5;
        assertFalse(out.limp());
        assertEquals(2, out.channelsToSend(2));
        out.pwmEnabled = false;
        assertTrue(out.limp());
        assertEquals("a limp shovel gets no position (that would turn its signal back on)", 0, out.channelsToSend(2));
        assertEquals(0, out.channelsToSend(1));
        out.pwmEnabled = true;
        out.commanded = false;
        assertEquals("not commanded and not limp: still nothing", 0, out.channelsToSend(2));
        out.commanded = true;
        out.positionCmd = Double.NaN;
        assertEquals("a non-finite command is never sent", 0, out.channelsToSend(2));
    }

    @Test
    public void limpRoundTrips() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = false;
        out.positionCmd = 0.125;
        out.pwmEnabled = false;
        LogRecord r = new LogRecord();
        out.write(r);
        r.flip();
        ShovelOutputs back = new ShovelOutputs();
        back.read(r);
        assertFalse(back.pwmEnabled);
        assertFalse(back.commanded);
        assertEquals(0.125, back.positionCmd, 0.0);
        assertEquals("one byte more than M1's record", 1 + 8 + 1, r.length());
    }

    @Test
    public void thePlaceholderChannelCountIsOneOrTwo() {
        assertTrue(ShovelIO.CHANNELS >= 1 && ShovelIO.CHANNELS <= ShovelInputs.MAX_CHANNELS);
        assertEquals(ShovelIO.CHANNELS, new ShovelInputs().channels);
    }
}
