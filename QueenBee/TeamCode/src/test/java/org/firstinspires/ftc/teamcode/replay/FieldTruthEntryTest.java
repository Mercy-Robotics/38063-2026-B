package org.firstinspires.ftc.teamcode.replay;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.sim.Scenarios;

/** The sim's true pose is a pose entry with no role, so a dashboard never mistakes it for a robot value. */
public class FieldTruthEntryTest {
    @Test
    public void truthIsAPoseInThePedroFrameWithNoRole() throws Exception {
        WpilogReader.Log log = WpilogReader.read(ReplayParityTest.golden());
        WpilogReader.Entry e = log.entry(LogSchema.FIELD_TRUTH);
        assertNotNull("the SIM golden has /Field/Truth", e);
        assertEquals(WpilogWriter.TYPE_DOUBLE_ARRAY, e.type);
        assertTrue(e.metadata, e.metadata.contains("\"kind\":\"pose\""));
        assertTrue(e.metadata, e.metadata.contains("\"frame\":\"pedro\""));
        assertTrue(e.metadata, e.metadata.contains("\"units\":\"m\""));
        assertFalse("truth has no role: " + e.metadata, e.metadata.contains("\"role\""));
        for (WpilogReader.Record r : e.records) {
            assertEquals("[x, y, headingRad]", 24, r.payload.length);
        }
    }

    @Test
    public void truthIsWrittenEveryLoop() throws Exception {
        byte[] g = ReplayParityTest.golden();
        ReplayLog log = ReplayLog.parse(g, LogSchema.standard(LogMetadata.World.SIM));
        assertTrue(log.loops() > 0);
        for (int i = 0; i < log.loops(); i++) {
            double[] t = log.truth(i);
            assertNotNull("loop " + log.loopIndex(i) + " has a truth pose", t);
            assertEquals(3, t.length);
        }
        double[] first = log.truth(0);
        assertEquals("the square starts at its corner", Scenarios.SQUARE_X0,
                first[0], 0.01);
    }

    @Test
    public void aRobotLogHasNoTruthEntry() {
        assertFalse(LogSchema.standard(LogMetadata.World.ROBOT).hasTruth());
        assertTrue(LogSchema.standard(LogMetadata.World.SIM).hasTruth());
    }
}
