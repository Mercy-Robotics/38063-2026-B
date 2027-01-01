package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.junit.Test;

public class IndexerIOHardwareTest extends HardwareTestBase {
    @Test
    public void reverseIsLimitedAtTheMotorAndForwardIsNot() {
        Fakes.Motor dev = new Fakes.Motor();
        CachedMotor roller = new CachedMotor(dev, "indexer", OutputCache.HUB_EH, false, true, 6.0, cache, faults, slow);
        CachedCrServo gate = new CachedCrServo(new Fakes.CrServo(), "gate", OutputCache.HUB_CH, false, cache, faults,
                slow);
        IndexerIOHardware io = new IndexerIOHardware(roller, gate, null, null, null, null, loop, tx, faults);
        IndexerOutputs out = new IndexerOutputs();
        // each step changes the sent value, so the write cache passes every one
        double[] asked = {-1.0, 0.9, -0.6, -0.2, Double.NaN};
        double[] sent = {-0.4, 0.9, -0.4, -0.2, 0.0};
        for (int k = 0; k < asked.length; k++) {
            nextLoop();
            out.rollerPower = asked[k];
            io.applyOutputs(out);
            assertEquals("asked " + asked[k], sent[k], dev.powers.get(dev.powers.size() - 1), 1e-9);
        }
    }
}
