package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

public class WallSensorIOHardwareTest {
    private static final int F = WallSensorInputs.FRONT;
    private final HardwareLoop loop = new HardwareLoop(new Fakes.FakeClock());
    private final Faults faults = new Faults();
    private final Fakes.Range range = new Fakes.Range();
    private final WallSensorIOHardware io = new WallSensorIOHardware(range, null, null, null, loop, new TxCounter(),
            faults);
    private final WallSensorInputs in = new WallSensorInputs();

    private void poll(boolean answers, double seconds) {
        for (double end = loop.tS + seconds; loop.tS < end;) {
            loop.tS += 0.1;
            loop.schedule.plan(0, true, false, false, false, false);
            range.status = answers ? 4 : 0;
            io.updateInputs(in);
        }
    }

    /** The SDK answers zeros, with no error, for a sensor that is not plugged in. */
    @Test
    public void aFrontSensorThatStopsAnsweringIsUnpluggedAfterOneSecond() {
        poll(true, 1.0);
        assertTrue(in.connected[F]);
        poll(false, 0.5);
        assertTrue("one slow reading is no fault", in.connected[F]);
        poll(false, 1.0);
        assertFalse(in.connected[F]);
        assertFalse(faults.connected(0));
        loop.tS += 5.0; // away from every wall: not polled
        poll(false, 0.3);
        assertFalse("only a reading brings it back", in.connected[F]);
        poll(true, 0.1);
        assertTrue(in.connected[F]);
        assertTrue(faults.connected(0));
        loop.tS += 5.0;
        poll(false, 0.3);
        assertTrue("the time without polls does not count", in.connected[F]);
        assertEquals(300, in.raw[F], 0.0);
    }

    @Test
    public void aFrontSensorMissingFromTheStartIsFound() {
        poll(false, 1.5);
        assertFalse(in.connected[F]);
    }
}
