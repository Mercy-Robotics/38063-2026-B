package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.junit.Test;

/** The sim sensors match the hardware, and the robot starts AUTO from the field setup rule, not from sim truth. */
public class SensorTruthTest {
    @Test
    public void theShippedGainReadsTheSimLasersTrue() {
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            assertEquals(0.2, SimBus.WallVolts.of(0.2) * QbTuning.Loc.WALL_GAIN[f] / 1000.0, 1e-4);
            assertEquals("full scale beyond 1 m", 1.0, SimBus.WallVolts.of(2.5) * QbTuning.Loc.WALL_GAIN[f] / 1000.0, 1e-4);
        }
    }

    @Test
    public void aSettledHiveTakesShotsAgainAfterAShortRunOfAgreeingFrames() {
        HiveModel h = new HiveModel();
        long t = 1_000_000_000L;
        for (int i = 0; i < 20; i++) {
            h.reportFit(TagMap.HIVE_RED, HiveModel.FIT_AUD_UP, t += 20_000_000L);
        }
        for (int i = 0; i < 50; i++) { // swinging
            h.reportFit(TagMap.HIVE_RED, HiveModel.FIT_NEITHER, t += 20_000_000L);
        }
        for (int i = 0; i < 10; i++) { // confirmed, not yet at rest
            h.reportFit(TagMap.HIVE_RED, HiveModel.FIT_REAR_UP, t += 20_000_000L);
        }
        assertFalse(h.audUp(TagMap.HIVE_RED));
        assertTrue(h.midTip(TagMap.HIVE_RED, t));
        for (int i = 0; i < 20; i++) {
            h.reportFit(TagMap.HIVE_RED, HiveModel.FIT_REAR_UP, t += 20_000_000L);
        }
        assertFalse("0.3 s of agreement ends the window", h.midTip(TagMap.HIVE_RED, t));
    }

    @Test
    public void autoInitAssumesTheSetupStateOnlyUntilTagsConfirm() {
        SimKineticPort kinetic = new SimKineticPort();
        MatchRunner r = new MatchRunner(GoldenRuns.options(), SimTiming.Mode.CHARGED, kinetic, GoldenRuns.hooks(kinetic, null));
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);
        HiveModel h = r.robot.localization().hives();
        r.loop();
        assertTrue(h.audUp(TagMap.HIVE_RED));
        assertFalse(h.audUp(TagMap.HIVE_BLUE));
        assertTrue(h.confidence(TagMap.HIVE_RED) > 0.0);
        h.reset();
        for (int i = 0; i < 20; i++) { // tags see the other state
            h.reportFit(TagMap.HIVE_RED, HiveModel.FIT_REAR_UP, 1_000_000_000L + i * 20_000_000L);
        }
        assertTrue(h.confident(TagMap.HIVE_RED));
        r.loop();
        assertFalse("the setup rule never overrides tags", h.audUp(TagMap.HIVE_RED));
    }
}
