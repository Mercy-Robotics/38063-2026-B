package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.sim.PedroRig;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

import java.io.File;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.List;
import java.util.TreeSet;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/**
 * Pedro 3.0.1's wall-time sources (ARCHITECTURE.md 6.4, M1-PLAN.md 5.1 point 2 and G6; recorded in
 * {@code docs/m1/PEDRO-SPIKE.md}). The list below is every class in the Pedro core jar that calls
 * {@code System.nanoTime} or {@code System.currentTimeMillis}, with how Queen Bee's configuration reaches it. The
 * test fails when a Pedro upgrade adds or removes one, so the verdict is re-checked at every move.
 */
public class PedroTimeSourcesTest {
    /** {class in the jar, the wall-time use, how Queen Bee reaches it, whether it reaches the wheel powers}. */
    static final String[][] SOURCES = {
            {"com/pedropathing/follower/Follower",
                    "update() measures its own dt with System.nanoTime",
                    "AVOIDED: PedroBridge always calls update(dt) with the logged loop dt", "no"},
            {"com/pedropathing/utils/Timer",
                    "nanoTime stopwatch; Foresight builds one and reads it in timeoutCondition()",
                    "REACHED: Foresight resets it on follow/hold and reads it only in calculateHold to clear its busy flag",
                    "no (only isBusy(); LegEnd never reads it)"},
            {"com/pedropathing/controllers/PIDController",
                    "constructor, reset(), calculate(double, double) and calculate(double, double, double): dt from nanoTime",
                    "NOT REACHED: Queen Bee's Foresight config holds proportional, static, and feedforward controllers only "
                            + "(PiecewiseController wraps proportional ones)", "would (the derivative and the integral)"},
            {"com/pedropathing/controllers/Controller$TimedController",
                    "the integral(...) and derivative(...) controllers: dt from nanoTime",
                    "NOT REACHED: same configuration rule", "would"},
            {"com/pedropathing/localization/FusionLocalizer",
                    "its predict step stamps readings with nanoTime",
                    "NOT REACHED: the localizer is PedroLocalizerShim", "would"},
    };

    /** Every Pedro core class whose bytecode names a wall-clock call is in {@link #SOURCES}, and nothing else. */
    @Test
    public void everyWallTimeCallInPedroCoreIsListed() throws Exception {
        File jar = new File(Follower.class.getProtectionDomain().getCodeSource().getLocation().toURI());
        TreeSet<String> found = new TreeSet<>();
        try (ZipFile zip = new ZipFile(jar)) {
            Enumeration<? extends ZipEntry> e = zip.entries();
            while (e.hasMoreElements()) {
                ZipEntry z = e.nextElement();
                if (!z.getName().endsWith(".class")) {
                    continue;
                }
                String text;
                try (InputStream in = zip.getInputStream(z)) {
                    text = new String(readAll(in), StandardCharsets.ISO_8859_1);
                }
                if (text.contains("java/lang/System") && (text.contains("nanoTime") || text.contains("currentTimeMillis"))) {
                    found.add(z.getName().replace(".class", ""));
                }
            }
        }
        TreeSet<String> listed = new TreeSet<>();
        for (String[] s : SOURCES) {
            listed.add(s[0]);
        }
        assertEquals("Pedro core wall-time classes (update SOURCES and docs/m1/PEDRO-SPIKE.md)", listed, found);
        assertTrue("the jar checked is Pedro core 3.0.1, got " + jar.getName(), jar.getName().equals("core-3.0.1.jar"));
    }

    /**
     * The spike's core check (verdict V1): the same run with back-to-back loops and with wall-clock sleeps between
     * loops gives the same four wheel powers, bit for bit, on every loop, through the path, the brake, and the end hold.
     */
    @Test
    public void realPacingDoesNotChangeOneOutputBit() {
        PedroRig.Trace fast = run(PedroBridge.foresightConfig(), PedroRig.NONE);
        PedroRig.Trace slow = run(PedroBridge.foresightConfig(), PedroTimeSourcesTest::sleepy);
        assertEquals("first loop whose wheel powers differ under real pacing", -1, fast.firstPowerDifference(slow));
    }

    /**
     * Negative control: a heading PID with a derivative (PIDController.calculate(double, double), wall-clock dt)
     * does change the powers under different pacing, so the check above can see a reached time source.
     */
    @Test
    public void aWallClockPidWouldBeSeen() {
        PedroRig.Trace fast = run(withPidHeading(), PedroRig.NONE);
        PedroRig.Trace slow = run(withPidHeading(), PedroTimeSourcesTest::sleepy);
        assertNotEquals("a PID with a derivative must change under pacing", -1, fast.firstPowerDifference(slow));
    }

    /** No team main class reads Pedro's busy flag or its timeouts (only LegEnd ends a leg). */
    @Test
    public void noQueenBeeDecisionReadsPedroTimers() {
        List<String> bad = new ArrayList<>();
        for (File f : SimFiles.javaFiles(SimFiles.teamMainDir())) {
            if (f.getPath().replace('\\', '/').contains("/com/kinetic/")) {
                continue;
            }
            String code = SimFiles.code(SimFiles.read(f));
            if (code.matches("(?s).*(\\.isBusy\\s*\\(|timeoutCondition|timeoutConstraint|atParametricEnd).*")
                    && code.contains("com.pedropathing")) {
                bad.add(f.getName());
            }
        }
        assertEquals("classes that read Pedro's busy flag or timeouts", new ArrayList<String>(), bad);
    }

    private static PedroRig.Trace run(ForesightConfig config, PedroRig.Pacer pacer) {
        SimWorld.Options o = new SimWorld.Options().seed(7).start(0.9, 0.9, 0.0);
        PedroRig rig = new PedroRig(o, config);
        // A leg with a quarter turn, then 100 loops of the end hold (past Foresight's hold timeout on any pacing).
        return rig.run(PedroRig.line(0.9, 0.9, 0.0, 1.8, 1.3, Math.PI / 2), 200, pacer);
    }

    /** Sleeps 2 to 4 ms between loops, and 40 ms every 50th loop (past Pedro's 1 ms PID floor and its hold timer). */
    private static void sleepy(int loop) {
        try {
            Thread.sleep(loop % 50 == 49 ? 40 : 2 + (loop % 3));
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private static ForesightConfig withPidHeading() {
        return new ForesightConfig(c -> {
            PedroBridge.applyTuning(c);
            c.headingFeedback.set(Controller.pid(4.0, 0.0, 0.4));
        });
    }

    private static byte[] readAll(InputStream in) throws java.io.IOException {
        java.io.ByteArrayOutputStream out = new java.io.ByteArrayOutputStream();
        byte[] buf = new byte[8192];
        int n;
        while ((n = in.read(buf)) > 0) {
            out.write(buf, 0, n);
        }
        return out.toByteArray();
    }
}
