package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * Tunables reach loop logic only through the step-3 snapshot (KINETIC-PLAN.md 3 rule 3; ARCHITECTURE.md 25.2 item 3;
 * review R3 and finding 2, 2026-12-14). Kinetic writes the non-final {@code QbTuning} statics on its own thread at any
 * moment, so a loop that reads one directly can use an edit on loop N that the log records at loop N+1, and replay then
 * differs. Loop code reads {@code RobotState.tuning} ({@code config/TuningView}) instead.
 * <p>
 * This scan finds every read of a non-final {@code QbTuning} field outside {@code config/}, both {@code QbTuning.X.F} and
 * {@code X.F} after {@code import ...QbTuning.X}. A file may do it only if it is listed in {@link #ALLOWED} with its reason:
 * setup code that reads once, a hardware conversion whose result is the logged input, or a skeleton class that
 * {@code Robot} does not run yet (each must switch to the view when it is wired). A listed file that no longer reads a live
 * tunable fails too, so the list only shrinks.
 */
public class TunableReadsTest {
    static final String TUNING = SourceScan.ROOT_PACKAGE + ".config.QbTuning";

    /** Files that may read a non-final {@code QbTuning} field, and why. */
    static final Map<String, String> ALLOWED = new LinkedHashMap<>();

    static {
        ALLOWED.put("drive/PedroBridge.java", "applyTuning: read once when the follower is built (setup, whileRunning = false)");
        ALLOWED.put("io/hardware/AxonFeedback.java", "volts-to-degrees conversion before the input is logged");
        // Skeleton classes Robot does not run in M1: each reads RobotState.tuning when it is wired (M4 to M6).
        ALLOWED.put("auto/routes/RouteCatalog.java", "not run by Robot yet (M6)");
        ALLOWED.put("core/SoftLimits.java", "not run by Robot yet (M5)");
        ALLOWED.put("drive/AccelLimiter.java", "not run by Robot yet (M5)");
        ALLOWED.put("drive/GoToPose.java", "not run by Robot yet (M6)");
        ALLOWED.put("localization/ContactAnchors.java", "not run by Robot yet (M3)");
        ALLOWED.put("localization/LimelightGeometry.java", "not run by Robot yet (M3)");
        ALLOWED.put("localization/LimelightTracker.java", "not run by Robot yet (M3)");
        ALLOWED.put("localization/PoseHistory.java", "not run by Robot yet (M3)");
        ALLOWED.put("localization/WallRanging.java", "not run by Robot yet (M3)");
        ALLOWED.put("shot/FireControl.java", "not run by Robot yet (M4)");
        ALLOWED.put("shot/ShotSelector.java", "not run by Robot yet (M4)");
        ALLOWED.put("subsystems/ColorClassifier.java", "not run by Robot yet (M5)");
        ALLOWED.put("subsystems/LedPattern.java", "not run by Robot yet (M5)");
        ALLOWED.put("subsystems/TurretController.java", "not run by Robot yet (M5)");
        ALLOWED.put("subsystems/TurretWrap.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/BallCounter.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/IndexerLogic.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/IntakeLogic.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/LiftLogic.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/PassMeter.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/PurgeCheck.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/TurretHoming.java", "not run by Robot yet (M5)");
        ALLOWED.put("superstructure/TurretStallWatch.java", "not run by Robot yet (M5)");
    }

    static final Pattern QUALIFIED = Pattern.compile("\\bQbTuning\\s*\\.\\s*([A-Z]\\w*)\\s*\\.\\s*([A-Z_][A-Z0-9_]*)\\b");
    static final Pattern NESTED_IMPORT = Pattern.compile(
            "(?m)^\\s*import\\s+" + Pattern.quote(TUNING) + "\\.([A-Z]\\w*)\\s*;");

    @Test
    public void loopLogicReadsTunablesOnlyThroughTheView() {
        List<String> bad = new ArrayList<>();
        Set<String> stillReading = new LinkedHashSet<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.pkg.equals("config") || f.pkg.startsWith("config/")) {
                continue;
            }
            List<String> reads = liveReadsIn(f);
            if (reads.isEmpty()) {
                continue;
            }
            stillReading.add(f.rel);
            if (!ALLOWED.containsKey(f.rel)) {
                for (String r : reads) {
                    bad.add(f.rel + " reads the live tunable QbTuning." + r
                            + " (read RobotState.tuning, the step-3 snapshot, or list the file with a reason)");
                }
            }
        }
        for (String rel : ALLOWED.keySet()) {
            if (!stillReading.contains(rel)) {
                bad.add(rel + " is listed but reads no live tunable: remove it from ALLOWED");
            }
        }
        if (!bad.isEmpty()) {
            fail("loopLogicReadsTunablesOnlyThroughTheView: " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
    }

    @Test
    public void theScanFindsBothSpellings() {
        String root = SourceScan.ROOT_PACKAGE;
        assertEquals(1, liveReadsIn(new JavaFile("drive/Bad.java",
                "double x = QbTuning.DrivePath.LEG_SETTLE_S;")).size());
        assertEquals(1, liveReadsIn(new JavaFile("drive/Bad.java",
                "import " + root + ".config.QbTuning.DrivePath;\nclass B { double x = DrivePath.LEG_SETTLE_S; }")).size());
        assertEquals("a final constant is fine", 0, liveReadsIn(new JavaFile("io/Ok.java",
                "double x = QbTuning.Io.MOTOR_THRESHOLD;")).size());
        assertEquals("a comment is fine", 0, liveReadsIn(new JavaFile("drive/Ok.java",
                "// QbTuning.DrivePath.LEG_SETTLE_S\nint i;")).size());
    }

    /** "Nested.FIELD" of every non-final {@code QbTuning} field the file reads. */
    static List<String> liveReadsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        Matcher m = QUALIFIED.matcher(f.code);
        while (m.find()) {
            if (isLive(m.group(1), m.group(2))) {
                out.add(m.group(1) + "." + m.group(2));
            }
        }
        Matcher imp = NESTED_IMPORT.matcher(f.text);
        while (imp.find()) {
            String nested = imp.group(1);
            Matcher u = Pattern.compile("(?<![\\w.])" + nested + "\\s*\\.\\s*([A-Z_][A-Z0-9_]*)\\b").matcher(f.code);
            while (u.find()) {
                if (isLive(nested, u.group(1))) {
                    out.add(nested + "." + u.group(1));
                }
            }
        }
        return out;
    }

    private static boolean isLive(String nested, String field) {
        try {
            Class<?> c = Class.forName(TUNING + "$" + nested, false, TunableReadsTest.class.getClassLoader());
            Field fld = c.getDeclaredField(field);
            int mod = fld.getModifiers();
            return Modifier.isStatic(mod) && !Modifier.isFinal(mod);
        } catch (ClassNotFoundException | NoSuchFieldException e) {
            return false;
        }
    }
}
