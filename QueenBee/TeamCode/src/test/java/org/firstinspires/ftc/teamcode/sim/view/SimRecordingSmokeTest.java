package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Map;

/**
 * {@code SimRecordingSmokeTest} (SIM-3D-DESIGN 10.4, AdvantageScope part): a short recorded TeleOp run (INIT, then
 * TELEOP with AUTO_SCORE and one forced TIP of the red HIVE) gives a WPILOG that an independent reader parses, with
 * every {@code AScope/*} entry and its schemas, rising timestamps, 45 to 55 frames per second, struct payloads of whole
 * structs, the AdvantageScope poses equal to the frame-P truth through the frame A transform, the HIVE pose following
 * the tip state, the unit rules (pose entries in m with pose metadata, {@code Sim/*} in inches with no pose kind), the
 * {@code practice} phase marks, a size that extrapolates to 40 MB or less per match, and the same world state hash with
 * the recorder on or off.
 */
public class SimRecordingSmokeTest {
    static final long SEED = 7L;
    static final double PLAY_S = 10.0;
    static final double TIP_AFTER_START_S = 3.0;
    static final double MATCH_S = 158.0;

    private static byte[] bytes;
    private static double simS;
    private static long hashOn;
    private static SimRecorder recorder;

    @BeforeClass
    public static void record() {
        SimCalibration.apply();
        try {
            TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
            recorder = new SimRecorder(run.runner, "smoke");
            run.perLoop(recorder::tick);
            long t0 = run.world.nowNs();
            playShort(run);
            recorder.frame(run.world.nowNs());
            simS = (run.world.nowNs() - t0) * 1e-9;
            hashOn = run.world.stateHash();
            bytes = recorder.bytes();
        } finally {
            SimCalibration.restore();
        }
    }

    @AfterClass
    public static void release() {
        bytes = null;
        recorder = null;
    }

    static void playShort(TeleOpRun run) {
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.world.forceTip(Hives.RED, run.nowNs() + (long) (TIP_AFTER_START_S * 1e9));
        run.play(PLAY_S);
    }

    @Test
    public void everyAScopeEntryIsThereWithItsSchemas() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        assertEquals(0x0100, log.version);
        for (String name : WpiStruct.NAMES) {
            assertNotNull("schema " + name, log.schemas.get(name));
        }
        String[][] want = {
                {SimRecorder.ASCOPE_TRUTH, "struct:Pose2d"}, {SimRecorder.ASCOPE_ROBOT, "struct:Pose2d"},
                {"AScope/Pieces/Pollen", "struct:Pose3d[]"}, {"AScope/Pieces/NectarRed", "struct:Pose3d[]"},
                {"AScope/Pieces/NectarBlue", "struct:Pose3d[]"}, {SimRecorder.ASCOPE_HIVE_RED, "struct:Pose3d"},
                {SimRecorder.ASCOPE_HIVE_BLUE, "struct:Pose3d"}, {SimRecorder.ASCOPE_TRUE_ARC, "struct:Translation3d[]"},
                {SimRecorder.ASCOPE_ARC, "struct:Translation3d[]"}, {"/Field/Truth", "double[]"},
                {"/Field/Robot", "double[]"}, {"Sim/Hive/Red/Tip", "double"}, {"Sim/Hive/Blue/Tip", "double"},
                {"Sim/Hive/Red/Moving", "boolean"}, {"Sim/Hive/Red/UpCount", "double[]"},
                {"Sim/Pieces/Pollen", "double[]"}, {"Sim/Pieces/PollenIds", "double[]"},
                {"Sim/Pieces/PollenState", "double[]"}, {"Sim/Match/Phase", "string"}, {"Sim/Match/TimeS", "double"},
                {"Sim/Referee/Score", "double[]"}, {"Sim/Shot/Launches", "double"}, {"Sim/Shot/Fired", "boolean"},
                {"Sim/Truth/Turret", "double"}, {"Kinetic/Marks", "string"}, {"Sim/Meta", "string"}};
        for (String[] w : want) {
            IndependentWpilog.Entry e = log.entry(w[0]);
            assertNotNull(w[0], e);
            assertEquals(w[0], w[1], e.type);
            assertTrue(w[0] + " has data", !e.payloads.isEmpty());
        }
        String meta = new String(log.entry("Sim/Meta").payloads.get(0), StandardCharsets.UTF_8);
        assertTrue(meta, meta.contains("\"fieldModel\":\"manual\""));
        assertTrue(meta, meta.contains("\"robotModel\":\"\""));
    }

    @Test
    public void timestampsRiseAtTheFrameRateAndStructsAreWhole() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        for (IndependentWpilog.Entry e : log.byName.values()) {
            for (int i = 1; i < e.times.size(); i++) {
                assertTrue(e.name + " time rises", e.times.get(i) >= e.times.get(i - 1));
            }
            if (e.type.startsWith("struct:")) {
                int size = log.structSize(e.type.substring(7).replace("[]", ""));
                for (byte[] p : e.payloads) {
                    if (e.type.endsWith("[]")) {
                        assertEquals(e.name, 0, p.length % size);
                    } else {
                        assertEquals(e.name, size, p.length);
                    }
                }
            }
        }
        IndependentWpilog.Entry truth = log.entry(SimRecorder.ASCOPE_TRUTH);
        int n = truth.times.size();
        double spanS = (truth.times.get(n - 1) - truth.times.get(0)) * 1e-6;
        double hz = (n - 1) / spanS;
        assertTrue("frame rate " + hz, hz >= 45.0 && hz <= 55.0);
        assertEquals(recorder.frames, n);
        for (byte[] p : log.entry("AScope/Pieces/Pollen").payloads) {
            assertEquals(0, p.length % WpiStruct.POSE3D_BYTES);
        }
    }

    @Test
    public void ascopePosesAreTheTruthInFrameA() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        AScopeFrame f = AScopeFrame.manual();
        IndependentWpilog.Entry a = log.entry(SimRecorder.ASCOPE_TRUTH);
        IndependentWpilog.Entry p = log.entry("/Field/Truth");
        IndependentWpilog.Entry ab = log.entry(SimRecorder.ASCOPE_ROBOT);
        IndependentWpilog.Entry pb = log.entry("/Field/Robot");
        assertEquals(a.times, p.times);
        assertEquals(ab.times, pb.times);
        assertTrue("the belief is written once the pose is valid", ab.payloads.size() > a.payloads.size() / 2);
        for (int i = 0; i < a.payloads.size(); i++) {
            check(log, f, a, p, i);
        }
        for (int i = 0; i < ab.payloads.size(); i++) {
            check(log, f, ab, pb, i);
            double[] v = log.doubles(pb.payloads.get(i));
            assertTrue("no belief at the corner", Math.abs(v[0]) + Math.abs(v[1]) > 0.1);
        }
    }

    private static void check(IndependentWpilog log, AScopeFrame f, IndependentWpilog.Entry a, IndependentWpilog.Entry p,
                              int i) {
        Map<String, Double> pose = log.decodeAll(a.type, a.payloads.get(i)).get(0);
        double[] v = log.doubles(p.payloads.get(i));
        assertEquals(f.x(v[0], v[1]), pose.get("translation.x"), 1e-12);
        assertEquals(f.y(v[0], v[1]), pose.get("translation.y"), 1e-12);
        assertEquals(AScopeFrame.heading(v[2]), pose.get("rotation.value"), 1e-12);
    }

    @Test
    public void theHiveFollowsItsTipState() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        IndependentWpilog.Entry tip = log.entry("Sim/Hive/Red/Tip");
        double min = 1.0;
        for (byte[] p : tip.payloads) {
            min = Math.min(min, log.doubles(p)[0]);
        }
        assertTrue("the forced TIP reaches the other stop: " + min, min <= -0.99);
        IndependentWpilog.Entry pose = log.entry(SimRecorder.ASCOPE_HIVE_RED);
        assertEquals("one HIVE pose per tip-state change", tip.payloads.size(), pose.payloads.size());
        HiveView v = HiveView.manual();
        double[] want = new double[7];
        for (int i = 0; i < pose.payloads.size(); i++) {
            double s = log.doubles(tip.payloads.get(i))[0];
            assertEquals(tip.times.get(i), pose.times.get(i));
            v.poseA(Hives.RED, s, want);
            Map<String, Double> got = log.decodeAll(pose.type, pose.payloads.get(i)).get(0);
            assertEquals(want[0], got.get("translation.x"), 1e-12);
            assertEquals(want[1], got.get("translation.y"), 1e-12);
            assertEquals(want[2], got.get("translation.z"), 1e-12);
            assertEquals(want[3], got.get("rotation.q.w"), 1e-12);
            assertEquals(want[4], got.get("rotation.q.x"), 1e-12);
            assertEquals(want[5], got.get("rotation.q.y"), 1e-12);
            assertEquals(want[6], got.get("rotation.q.z"), 1e-12);
        }
        assertEquals("the blue HIVE never moved", 1, log.entry(SimRecorder.ASCOPE_HIVE_BLUE).payloads.size());
    }

    @Test
    public void unitsFollowTheRules() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        IndependentWpilog.Entry truth = log.entry("/Field/Truth");
        assertTrue(truth.metadata, truth.metadata.contains("\"kind\":\"pose\"")
                && truth.metadata.contains("\"units\":\"m\"") && truth.metadata.contains("\"frame\":\"pedro\""));
        for (byte[] p : truth.payloads) {
            double[] v = log.doubles(p);
            assertTrue("meters on a 3.66 m field", Math.abs(v[0]) < 3.7 && Math.abs(v[1]) < 3.7);
        }
        for (IndependentWpilog.Entry e : log.byName.values()) {
            if (e.name.startsWith("Sim/")) {
                assertTrue(e.name, !e.metadata.contains("\"kind\":\"pose\""));
            }
        }
        IndependentWpilog.Entry pieces = log.entry("Sim/Pieces/Pollen");
        assertTrue(pieces.metadata.contains("\"units\":\"in\""));
        double most = 0.0;
        for (byte[] p : pieces.payloads) {
            for (double x : log.doubles(p)) {
                most = Math.max(most, Math.abs(x));
            }
        }
        assertTrue("inches inside the field: " + most, most > 3.7 && most < 145.0);
    }

    @Test
    public void phaseMarksAndShotChannels() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        StringBuilder marks = new StringBuilder();
        for (byte[] p : log.entry("Kinetic/Marks").payloads) {
            marks.append(new String(p, StandardCharsets.UTF_8)).append('\n');
        }
        assertTrue(marks.toString(), marks.toString().contains("{\"kind\":\"practice\",\"label\":\"TRANSITION\","
                + "\"data\":{\"phase\":\"transition\"}}"));
        assertTrue(marks.toString(), marks.toString().contains("\"data\":{\"phase\":\"teleop\"}"));
        List<byte[]> phases = log.entry("Sim/Match/Phase").payloads;
        assertEquals("TELEOP", new String(phases.get(phases.size() - 1), StandardCharsets.UTF_8));
        // launches counted in Sim/Shot/Launches match the shot marks and the true arcs written
        double[] launches = log.doubles(last(log.entry("Sim/Shot/Launches").payloads));
        int shotMarks = marks.toString().split("\"kind\":\"shot\"", -1).length - 1;
        assertEquals((int) launches[0], shotMarks);
        if (launches[0] > 0) {
            boolean arc = false;
            for (byte[] p : log.entry(SimRecorder.ASCOPE_TRUE_ARC).payloads) {
                arc |= p.length >= 3 * WpiStruct.TRANSLATION3D_BYTES;
            }
            assertTrue("a true arc was drawn", arc);
        }
    }

    @Test
    public void bothReadersAgree() throws WpilogReader.FormatException {
        IndependentWpilog mine = new IndependentWpilog(bytes);
        WpilogReader.Log theirs = WpilogReader.read(bytes);
        assertEquals(0, theirs.badRecords);
        assertTrue(!theirs.truncated);
        assertEquals(mine.byName.size(), theirs.entries.size());
        int records = 0;
        for (IndependentWpilog.Entry e : mine.byName.values()) {
            records += e.payloads.size();
            assertEquals(e.name, e.payloads.size(), theirs.entry(e.name).records.size());
        }
        assertEquals(records, theirs.records.size());
    }

    @Test
    public void sizeExtrapolatesUnderTheBudget() {
        double perMatch = bytes.length / simS * MATCH_S;
        assertTrue("about " + Math.round(perMatch / 1e6) + " MB per match", perMatch <= 40e6);
    }

    @Test
    public void recordingChangesNothingInTheWorld() {
        SimCalibration.apply();
        try {
            TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
            playShort(run);
            assertEquals("state hash with the recorder off", hashOn, run.world.stateHash());
        } finally {
            SimCalibration.restore();
        }
    }

    private static byte[] last(List<byte[]> l) {
        return l.get(l.size() - 1);
    }
}
