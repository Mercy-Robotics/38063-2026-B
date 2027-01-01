package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/**
 * Loop code reads tunables only from {@code RobotState.tuning}, the logged snapshot. Kinetic writes the {@code QbTuning}
 * statics from its own thread, so a direct read could use an edit one loop before the log records it, and replay would
 * differ.
 */
public class TunableReadsTest {
    static final String TUNING = SourceScan.ROOT_PACKAGE + ".config.QbTuning";

    /** Files that may read a live tunable, and why. */
    static final Map<String, String> ALLOWED = new LinkedHashMap<>();

    static {
        ALLOWED.put("drive/PedroBridge.java", "applyTuning: read once when the follower is built (setup, whileRunning = false)");
        ALLOWED.put("opmodes/tuning/QbGateTuning.java", "tuning OpMode: the indexer direction check, read once at INIT");
        ALLOWED.put("opmodes/tuning/QbShovelTuning.java", "tuning OpMode: the start values, read once at INIT");
    }

    static final Pattern QUALIFIED = Pattern.compile("\\bQbTuning\\s*\\.\\s*([A-Z]\\w*)\\s*\\.\\s*([A-Z_][A-Z0-9_]*)\\b");
    static final Pattern NESTED_IMPORT = Pattern.compile(
            "(?m)^\\s*import\\s+" + Pattern.quote(TUNING) + "\\.([A-Z]\\w*)\\s*;");

    @Test
    public void loopLogicReadsTunablesOnlyThroughTheView() {
        SourceScan.assertClean(f -> f.pkg.startsWith("config") || ALLOWED.containsKey(f.rel) ? new ArrayList<>()
                : liveReadsIn(f));
        for (String rel : ALLOWED.keySet()) {
            assertFalse(rel + " reads no live tunable: remove it from ALLOWED",
                    liveReadsIn(SourceScan.mainFile(rel)).isEmpty());
        }
    }

    /** The value behind the allowed direct read and the view agree, off and on. */
    @Test
    public void theIndexerDirectionIsTheSameLiveAndInTheView() {
        boolean was = QbTuning.Indexer.DIRECTION_VERIFIED;
        assertFalse("shipped as not checked", was);
        try {
            for (boolean on : new boolean[] {false, true}) {
                QbTuning.Indexer.DIRECTION_VERIFIED = on;
                TuningShadow view = new TuningShadow();
                assertEquals(on, view.getBoolean(view.slotOf("Indexer.DIRECTION_VERIFIED", 0)));
            }
        } finally {
            QbTuning.Indexer.DIRECTION_VERIFIED = was;
        }
    }

    @Test
    public void theScanFindsBothSpellings() {
        SourceScan.assertCaught(TunableReadsTest::liveReadsIn, "drive/Bad.java",
                "double x = QbTuning.DrivePath.LEG_SETTLE_S;",
                "import " + TUNING + ".DrivePath;\nclass B { double x = DrivePath.LEG_SETTLE_S; }");
        SourceScan.assertPasses(TunableReadsTest::liveReadsIn, "io/Ok.java", "double x = OutputCache.MOTOR_THRESHOLD;",
                "// QbTuning.DrivePath.LEG_SETTLE_S\nint i;");
    }

    /** A live read of each non-final {@code QbTuning} field the file names. */
    static List<String> liveReadsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        Matcher m = QUALIFIED.matcher(f.code);
        while (m.find()) {
            if (isLive(m.group(1), m.group(2))) {
                out.add(f.at(m.start()) + " reads the live QbTuning." + m.group(1) + "." + m.group(2));
            }
        }
        Matcher imp = NESTED_IMPORT.matcher(f.text);
        while (imp.find()) {
            String nested = imp.group(1);
            Matcher u = Pattern.compile("(?<![\\w.])" + nested + "\\s*\\.\\s*([A-Z_][A-Z0-9_]*)\\b").matcher(f.code);
            while (u.find()) {
                if (isLive(nested, u.group(1))) {
                    out.add(f.at(u.start()) + " reads the live QbTuning." + nested + "." + u.group(1));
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
