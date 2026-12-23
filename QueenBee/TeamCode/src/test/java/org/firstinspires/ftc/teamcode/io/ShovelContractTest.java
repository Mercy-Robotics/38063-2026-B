package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShovelContractTest {
    @Test
    public void notCommandedSendsNothing() {
        ShovelOutputs out = new ShovelOutputs();
        assertFalse("the default is not commanded", out.commanded);
        out.positionCmd = 0.7;
        assertEquals(0, out.channelsToSend(2));
        out.commanded = true;
        assertEquals(2, out.channelsToSend(2));
        out.safe();
        assertFalse(out.commanded);
        assertEquals(0, out.channelsToSend(2));
    }

    @Test
    public void aNonFiniteCommandIsNeverSent() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = Double.NaN;
        assertEquals(0, out.channelsToSend(1));
        out.positionCmd = Double.POSITIVE_INFINITY;
        assertEquals(0, out.channelsToSend(1));
    }

    @Test
    public void aSecondChannelIsIgnoredOnAOneChannelShovel() {
        ShovelOutputs out = new ShovelOutputs();
        out.commanded = true;
        out.positionCmd = 0.3;
        assertEquals(1, out.channelsToSend(1));
        assertEquals("never more than two", 2, out.channelsToSend(5));
        assertEquals("a bad count still drives one", 1, out.channelsToSend(0));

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
    }
}
