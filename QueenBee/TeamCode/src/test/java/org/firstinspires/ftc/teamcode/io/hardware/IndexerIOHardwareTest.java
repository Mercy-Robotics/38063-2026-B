package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.junit.Test;

public class IndexerIOHardwareTest extends HardwareTestBase {
    @Test
    public void aLostControlHubReadMeansNotConnected() {
        CachedMotor roller = new CachedMotor(new Fakes.Motor(), "indexer", OutputCache.HUB_EH, false, true, 6.0, cache,
                faults, slow);
        CachedCrServo gate = new CachedCrServo(new Fakes.CrServo(), "gate", OutputCache.HUB_CH, false, cache, faults,
                slow);
        CachedServo escapement = new CachedServo(new Fakes.Servo(), "escapement", OutputCache.HUB_CH, false, cache,
                faults, slow);
        IndexerIOHardware io = new IndexerIOHardware(roller, gate, escapement, new Fakes.Color(), new Fakes.Digital(),
                null, loop, tx, faults);
        IndexerInputs in = new IndexerInputs();
        io.updateInputs(in);
        assertTrue(in.connected);
        loop.chOk = false;
        io.updateInputs(in);
        assertFalse("the beam reading is old", in.connected);
    }

    @Test
    public void bothDirectionsAreLimitedAtTheMotor() {
        Fakes.Motor dev = new Fakes.Motor();
        CachedMotor roller = new CachedMotor(dev, "indexer", OutputCache.HUB_EH, false, true, 6.0, cache, faults, slow);
        CachedCrServo gate = new CachedCrServo(new Fakes.CrServo(), "gate", OutputCache.HUB_CH, false, cache, faults,
                slow);
        IndexerIOHardware io = new IndexerIOHardware(roller, gate, null, null, null, null, loop, tx, faults);
        IndexerOutputs out = new IndexerOutputs();
        // each step changes the sent value, so the write cache passes every one
        // no battery reading yet: the fallback limits
        double[] asked = {-1.0, 0.9, -0.4, 0.5, -0.2, Double.NaN};
        double[] sent = {-0.21, 0.72, -0.21, 0.5, -0.2, 0.0};
        for (int k = 0; k < asked.length; k++) {
            nextLoop();
            out.rollerPower = asked[k];
            io.applyOutputs(out);
            assertEquals("asked " + asked[k], sent[k], dev.powers.get(dev.powers.size() - 1), 1e-9);
        }
        out.maxForwardPower = 0.8;
        nextLoop();
        out.rollerPower = 0.9;
        io.applyOutputs(out);
        assertEquals("the battery's limit", 0.8, dev.powers.get(dev.powers.size() - 1), 1e-9);
    }
}
