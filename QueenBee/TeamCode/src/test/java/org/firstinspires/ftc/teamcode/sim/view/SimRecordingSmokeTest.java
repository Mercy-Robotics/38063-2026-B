package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * {@code SimRecordingSmokeTest} (SIM-3D-DESIGN 10.4, the viewer contract G47): a short recorded TeleOp run (INIT, then
 * TELEOP with AUTO_SCORE and one forced TIP of the red HIVE) gives a WPILOG that an independent reader parses, with
 * every contract entry ({@link AScopeContract}) under its name and type, its role and frame metadata, and its schemas,
 * no other {@code AScope/*} entry, rising timestamps, 45 to 55 frames per second, struct payloads of whole structs, the
 * contract poses equal to the frame-P truth through the frame transform, the HIVE angles starting at the match start
 * (red -0.5236 rad, blue +0.5236) and following the tip state to the other stop, the phase strings, the unit rules (pose
 * entries in m with pose metadata, {@code Sim/*} in inches with no pose kind), the {@code practice} phase marks, a size
 * that extrapolates to 40 MB or less per match, and the same world state hash with the recorder on or off.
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
            // the manual view, not HiveView.fromSystem: a local -Pqb.hiveHalfSwingDeg must not fail the contract checks
            recorder = new SimRecorder(run.runner, "smoke", AScopeFrame.manual(), HiveView.manual());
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

    /**
     * AdvantageScope's timeline booleans (leading slash) agree with {@code AScope/Match/Phase} at every record, are
     * written at the first frame, and change exactly where the phase changes what they say.
     */
    @Test
    public void driverStationBooleansFollowThePhase() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        IndependentWpilog.Entry en = log.entry(AScopeContract.DS_ENABLED);
        IndependentWpilog.Entry au = log.entry(AScopeContract.DS_AUTONOMOUS);
        assertEquals(en.times, au.times);
        assertEquals("at the first frame", log.entry(AScopeContract.TRUTH).times.get(0), en.times.get(0));
        boolean sawEnabled = false;
        for (int k = 0; k < en.times.size(); k++) {
            String p = null;
            for (int j = 0; j < phase.times.size() && phase.times.get(j) <= en.times.get(k); j++) {
                p = new String(phase.payloads.get(j), StandardCharsets.UTF_8);
            }
            assertEquals("Enabled at " + en.times.get(k), AScopeContract.enabled(p), en.payloads.get(k)[0] != 0);
            assertEquals("Autonomous at " + en.times.get(k), AScopeContract.autonomous(p), au.payloads.get(k)[0] != 0);
            sawEnabled |= en.payloads.get(k)[0] != 0;
        }
        assertTrue("TELEOP is enabled", sawEnabled);
        for (int k = 1; k < en.times.size(); k++) {
            assertTrue("written on change only", en.payloads.get(k)[0] != en.payloads.get(k - 1)[0]
                    || au.payloads.get(k)[0] != au.payloads.get(k - 1)[0]);
        }
    }

    @Test
    public void everyAScopeEntryIsThereWithItsSchemas() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        assertEquals(0x0100, log.version);
        for (String name : WpiStruct.NAMES) {
            assertNotNull("schema " + name, log.schemas.get(name));
        }
        String[][] want = {
                {"AScope/Field/Truth", "struct:Pose2d"}, {"AScope/Field/Robot", "struct:Pose2d"},
                {"AScope/Field/Pieces/pollen", "struct:Pose3d[]"}, {"AScope/Field/Pieces/nectar/Red", "struct:Pose3d[]"},
                {"AScope/Field/Pieces/nectar/Blue", "struct:Pose3d[]"}, {"AScope/Field/Elements/hiveRed", "double"},
                {"AScope/Field/Elements/hiveBlue", "double"}, {"AScope/Field/Shots/TrueArc", "struct:Translation3d[]"},
                {"AScope/Field/Shots/Predicted", "struct:Translation3d[]"}, {"AScope/Match/Phase", "string"},
                {"/DriverStation/Enabled", "boolean"}, {"/DriverStation/Autonomous", "boolean"},
                {"/Field/Truth", "double[]"},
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
        int ascope = 0;
        for (String name : log.byName.keySet()) {
            ascope += name.startsWith(AScopeContract.ROOT) ? 1 : 0;
        }
        assertEquals("only the contract's AScope entries", 10, ascope);
        assertNull("the old names are gone", log.entry("AScope/Truth"));
        assertNull(log.entry("AScope/Field/HiveRed"));
        assertNull(log.entry(AScopeContract.COMPONENTS));
    }

    @Test
    public void everyContractEntryCarriesItsRoleAndFrame() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        String[][] want = {
                {"AScope/Field/Truth", "{\"role\":\"truthPose\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Robot", "{\"role\":\"estimatedPose\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Pieces/pollen", "{\"role\":\"gamePieces\",\"element\":\"pollen\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Pieces/nectar/Red",
                        "{\"role\":\"gamePieces\",\"element\":\"nectar\",\"alliance\":\"red\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Pieces/nectar/Blue",
                        "{\"role\":\"gamePieces\",\"element\":\"nectar\",\"alliance\":\"blue\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Elements/hiveRed",
                        "{\"role\":\"fieldComponent\",\"component\":\"hiveRed\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Elements/hiveBlue",
                        "{\"role\":\"fieldComponent\",\"component\":\"hiveBlue\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Shots/TrueArc", "{\"role\":\"shotPath\",\"frame\":\"ftc\"}"},
                {"AScope/Field/Shots/Predicted", "{\"role\":\"shotPath\",\"frame\":\"ftc\"}"},
                {"AScope/Match/Phase", "{\"role\":\"matchPhase\"}"}};
        for (String[] w : want) {
            assertEquals(w[0], w[1], log.entry(w[0]).metadata);
        }
        for (IndependentWpilog.Entry e : log.byName.values()) {
            if (e.name.startsWith(AScopeContract.ROOT)) {
                assertTrue(e.name + " has a role: " + e.metadata, e.metadata.startsWith("{\"role\":\""));
            }
        }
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
        IndependentWpilog.Entry truth = log.entry(AScopeContract.TRUTH);
        int n = truth.times.size();
        double spanS = (truth.times.get(n - 1) - truth.times.get(0)) * 1e-6;
        double hz = (n - 1) / spanS;
        assertTrue("frame rate " + hz, hz >= 45.0 && hz <= 55.0);
        assertEquals(recorder.frames, n);
        for (byte[] p : log.entry("AScope/Field/Pieces/pollen").payloads) {
            assertEquals(0, p.length % WpiStruct.POSE3D_BYTES);
        }
    }

    @Test
    public void ascopePosesAreTheTruthInFrameA() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        AScopeFrame f = AScopeFrame.manual();
        IndependentWpilog.Entry a = log.entry(AScopeContract.TRUTH);
        IndependentWpilog.Entry p = log.entry("/Field/Truth");
        IndependentWpilog.Entry ab = log.entry(AScopeContract.ROBOT);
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
    public void theHiveAnglesStartAtTheMatchStartAndFollowTheTipState() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        double stop = StrictMath.toRadians(30.0);
        IndependentWpilog.Entry red = log.entry(AScopeContract.HIVE_RED);
        IndependentWpilog.Entry blue = log.entry(AScopeContract.HIVE_BLUE);
        // match start (manual 10.3, EFG 11.1): red audience CELL up, blue rear (scoring) CELL up
        assertEquals(-stop, log.doubles(red.payloads.get(0))[0], 1e-12);
        assertEquals(-0.5236, log.doubles(red.payloads.get(0))[0], 1e-4);
        assertEquals(1.0, log.doubles(log.entry("Sim/Hive/Red/Tip").payloads.get(0))[0], 0.0);
        assertEquals(1, blue.payloads.size());
        assertEquals("the blue HIVE never moved", +stop, log.doubles(blue.payloads.get(0))[0], 1e-12);
        assertEquals(-1.0, log.doubles(log.entry("Sim/Hive/Blue/Tip").payloads.get(0))[0], 0.0);
        // the forced TIP takes red to the other stop (rear CELL up, positive), and every angle is s times the stop
        IndependentWpilog.Entry tip = log.entry("Sim/Hive/Red/Tip");
        assertEquals("one angle per tip-state change", tip.payloads.size(), red.payloads.size());
        double max = -1.0;
        for (int i = 0; i < red.payloads.size(); i++) {
            double s = log.doubles(tip.payloads.get(i))[0];
            double a = log.doubles(red.payloads.get(i))[0];
            assertEquals(tip.times.get(i), red.times.get(i));
            assertEquals(-s * stop, a, 1e-12);
            assertTrue("within the stops: " + a, Math.abs(a) <= stop + 1e-12);
            max = Math.max(max, a);
        }
        assertEquals("the forced TIP reaches the rear-up stop", stop, max, 1e-12);
    }

    @Test
    public void phaseStringsFollowTheMatch() {
        IndependentWpilog log = new IndependentWpilog(bytes);
        List<byte[]> p = log.entry(AScopeContract.PHASE).payloads;
        assertEquals(2, p.size());
        assertEquals("transition", new String(p.get(0), StandardCharsets.UTF_8));
        assertEquals("teleop", new String(p.get(1), StandardCharsets.UTF_8));
        assertEquals((long) log.entry(AScopeContract.PHASE).times.get(1), firstTime(log, "Sim/Match/Phase", "TELEOP"));
        // the practice marks give the same timeline (string and time) as the contract entry
        IndependentWpilog.Entry marks = log.entry("Kinetic/Marks");
        List<String> markPhases = new ArrayList<>();
        List<Long> markTimes = new ArrayList<>();
        for (int i = 0; i < marks.payloads.size(); i++) {
            String ph = AScopeLogConvert.practicePhase(new String(marks.payloads.get(i), StandardCharsets.UTF_8));
            if (ph != null) {
                markPhases.add(ph);
                markTimes.add(marks.times.get(i));
            }
        }
        List<String> entryPhases = new ArrayList<>();
        for (byte[] b : p) {
            entryPhases.add(new String(b, StandardCharsets.UTF_8));
        }
        assertEquals(entryPhases, markPhases);
        assertEquals(log.entry(AScopeContract.PHASE).times, markTimes);
    }

    private static long firstTime(IndependentWpilog log, String entry, String value) {
        IndependentWpilog.Entry e = log.entry(entry);
        for (int i = 0; i < e.payloads.size(); i++) {
            if (value.equals(new String(e.payloads.get(i), StandardCharsets.UTF_8))) {
                return e.times.get(i);
            }
        }
        return -1L;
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
            for (byte[] p : log.entry(AScopeContract.TRUE_ARC).payloads) {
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

    @Test
    public void thePartnerIsRecordedOnlyWhenThereIsOne() {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
        double[] out = new double[3];
        assertTrue("no partner in the solo run", !run.world.partnerPose(out));
        assertTrue(new IndependentWpilog(bytes).entry(SimRecorder.PARTNER).payloads.isEmpty());
        run.world.partnerRobot(1.0, 0.5, 0.5 * StrictMath.PI);
        SimRecorder rec = new SimRecorder(run.runner, "partner");
        rec.frame(run.world.nowNs());
        rec.frame(run.world.nowNs() + SimRecorder.FRAME_NS);
        IndependentWpilog.Entry e = new IndependentWpilog(rec.bytes()).entry(SimRecorder.PARTNER);
        assertEquals("written once while it stands still", 1, e.payloads.size());
        double[] v = new IndependentWpilog(rec.bytes()).doubles(e.payloads.get(0));
        assertEquals(1.0 * SimRecorder.M_TO_IN, v[0], 1e-9);
        assertEquals(0.5 * SimRecorder.M_TO_IN, v[1], 1e-9);
        assertEquals(90.0, v[2], 1e-9);
    }

    private static byte[] last(List<byte[]> l) {
        return l.get(l.size() - 1);
    }
}
