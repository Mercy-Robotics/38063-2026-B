package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings.Control;
import org.firstinspires.ftc.teamcode.config.Bindings.Job;
import org.firstinspires.ftc.teamcode.config.Bindings.Kind;
import org.firstinspires.ftc.teamcode.config.Bindings.OpMode;
import org.firstinspires.ftc.teamcode.config.Bindings.Pad;
import org.firstinspires.ftc.teamcode.config.Bindings.Phase;
import org.firstinspires.ftc.teamcode.config.Bindings.Row;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/**
 * The controls table (PORT-MAP.md 6.8, TEST-PLAN.md 4.2; ported {@code ControlSheetTest}): no control with two jobs in
 * one OpMode, phase, and mode; every action after PLAY a hold except Menu, the two picker presses, and the MANUAL preset
 * steps; A, B, and Menu unused in INIT; labels of 12 characters or fewer; the golden sheet equal; plus the reader.
 */
public class BindingsTest {
    /** The listed exceptions to "holds, not toggles" (P9 Menu, 6.2.6 picker, P4 MANUAL presets). */
    static final Set<Job> PRESS_EXCEPTIONS = EnumSet.of(Job.DRIVE_FRAME, Job.PICK_PREVIOUS, Job.PICK_NEXT,
            Job.PRESET_FARTHER, Job.PRESET_NEARER, Job.PRESET_RESET,
            // AUTONOMY.md 9, decision AU-2: gamepad 2's intent hints are taps (they never drive anything)
            Job.HINT_PARTNER_FLOWER, Job.HINT_PARTNER_FACE, Job.HINT_DEFENDER, Job.HINT_FLOWER_TAKEN);

    @Test
    public void noControlHasTwoJobsInOneOpModePhaseAndMode() {
        List<String> bad = new ArrayList<>();
        for (OpMode o : OpMode.values()) {
            for (Phase ph : Phase.values()) {
                for (TeleOpMode m : TeleOpMode.values()) {
                    Set<String> seen = new TreeSet<>();
                    for (Row r : Bindings.rows(o, ph)) {
                        if (!r.in(m)) {
                            continue;
                        }
                        for (int pad = 0; pad < 2; pad++) {
                            if (r.pad.covers(pad) && !seen.add(r.control + "@" + pad)) {
                                bad.add(r.toString());
                            }
                        }
                    }
                }
            }
        }
        assertEquals(bad.toString(), 0, bad.size());
    }

    @Test
    public void oneRowPerJobPerOpModePhaseAndMode() {
        for (OpMode o : OpMode.values()) {
            for (Phase ph : Phase.values()) {
                for (TeleOpMode m : TeleOpMode.values()) {
                    Set<Job> seen = EnumSet.noneOf(Job.class);
                    for (Row r : Bindings.rows(o, ph)) {
                        if (r.in(m)) {
                            assertTrue(r.toString(), seen.add(r.job));
                        }
                    }
                }
            }
        }
    }

    @Test
    public void everyActionAfterPlayIsAHoldExceptTheListedOnes() {
        Set<Job> pressesSeen = EnumSet.noneOf(Job.class);
        for (Row r : Bindings.rows()) {
            if (r.phase != Phase.PLAY) {
                continue;
            }
            if (r.kind == Kind.PRESS) {
                assertTrue("not a listed press exception: " + r, PRESS_EXCEPTIONS.contains(r.job));
                pressesSeen.add(r.job);
            } else {
                assertTrue(r.toString(), r.kind.isHoldLike());
                assertFalse("a listed press is a press: " + r, PRESS_EXCEPTIONS.contains(r.job));
            }
        }
        assertEquals("the exception list is exactly what the table uses", PRESS_EXCEPTIONS, pressesSeen);
    }

    @Test
    public void modeChangesAreOneSecondHolds() {
        for (Row r : Bindings.rows()) {
            if (r.job == Job.MODE_AUTO_SCORE || r.job == Job.MODE_AIM_ASSIST || r.job == Job.MODE_MANUAL
                    || r.job == Job.TO_MANUAL || r.job == Job.BACK_FROM_MANUAL || r.job == Job.INIT_CONFIRM
                    || r.job == Job.CANCEL_FORCED_PARK) {
                assertEquals(r.toString(), Kind.HOLD_1S, r.kind);
            }
        }
    }

    @Test
    public void aBAndMenuAreNeverUsedInInit() {
        for (Row r : Bindings.rows()) {
            if (r.phase == Phase.INIT) {
                assertFalse(r.toString(), r.control == Control.A || r.control == Control.B || r.control == Control.MENU);
            }
        }
    }

    @Test
    public void labelsAreTwelveCharactersOrFewerAndTextIsFilledIn() {
        for (Row r : Bindings.rows()) {
            assertTrue(r.toString(), !r.label.isEmpty() && r.label.length() <= Bindings.LABEL_MAX);
            assertFalse(r.toString(), r.booklet.isEmpty());
            assertTrue("a stick is an axis: " + r, r.control.isStick() == (r.kind == Kind.AXIS));
        }
    }

    @Test
    public void intakeAndIndexerJobsAreGamepadOneOnly() {
        for (Row r : Bindings.rows()) {
            if (r.job == Job.COLLECT || r.job == Job.INDEXER_BACK || r.job == Job.ROLLER_BACK
                    || r.job == Job.GENTLE_REVERSE) {
                assertEquals(r.toString(), Pad.ONE, r.pad);
            }
            if (r.job == Job.FLYWHEEL_BACK || r.job == Job.HAND_SHOT) {
                assertEquals("B and D-pad up stay on either pad: " + r, Pad.EITHER, r.pad);
            }
        }
    }

    @Test
    public void gamepadTwoHasOnlyThePickerTheCancelBAndDpadUp() {
        Set<Job> allowed = EnumSet.of(Job.PICK_PREVIOUS, Job.PICK_NEXT, Job.CANCEL_FORCED_PARK, Job.FLYWHEEL_BACK,
                Job.HAND_SHOT, Job.PRESET_FARTHER, Job.PRESET_NEARER, Job.PRESET_RESET, Job.HINT_PARTNER_FLOWER,
                Job.HINT_PARTNER_FACE, Job.HINT_DEFENDER, Job.HINT_FLOWER_TAKEN);
        for (Row r : Bindings.rows()) {
            if (r.pad != Pad.ONE) {
                assertTrue(r.toString(), allowed.contains(r.job));
            }
        }
    }

    @Test
    public void manualTeleOpRunsManualOnlyAndAutoHasInitRowsOnly() {
        for (Row r : Bindings.rows()) {
            if (r.opMode == OpMode.QB_MANUAL_TELEOP && r.phase == Phase.PLAY) {
                assertEquals(r.toString(), Bindings.bit(TeleOpMode.MANUAL), r.modes);
            }
            if (r.opMode == OpMode.QB_AUTO) {
                assertEquals(r.toString(), Phase.INIT, r.phase);
            }
        }
        assertNull(Bindings.rowFor(OpMode.QB_MANUAL_TELEOP, Phase.INIT, TeleOpMode.MANUAL, Job.MODE_AUTO_SCORE));
        assertNotNull(Bindings.rowFor(OpMode.QB_TELEOP, Phase.INIT, TeleOpMode.AUTO_SCORE, Job.MODE_MANUAL));
    }

    @Test
    public void goldenSheetEqual() {
        String want = Bindings.goldenSheet();
        if (ControlsFiles.writing()) {
            ControlsFiles.write(ControlsFiles.goldenSheet(), want);
        }
        assertEquals("golden sheet changed: rerun with -Pqb.writeControls=true and review the diff", want,
                ControlsFiles.read(ControlsFiles.goldenSheet()));
    }

    // ------------------------------------------------------------------------------------------------ the reader

    private static Bindings.Reader reader(OpMode o) {
        return new Bindings.Reader(o, new TuningShadow());
    }

    private static GamepadInputs pads() {
        GamepadInputs g = new GamepadInputs();
        g.connected[0] = true;
        g.connected[1] = true;
        return g;
    }

    @Test
    public void aButtonHeldAtStartNeedsAReleaseFirst() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        g.buttons[0] = GamepadInputs.RIGHT_BUMPER;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.0);
        assertFalse(r.pressed(Job.COLLECT));
        g.buttons[0] = 0;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.02);
        g.buttons[0] = GamepadInputs.RIGHT_BUMPER;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.04);
        assertTrue(r.pressed(Job.COLLECT));
        assertTrue(r.down(Job.COLLECT));
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.06);
        assertFalse(r.pressed(Job.COLLECT));
        assertTrue(r.down(Job.COLLECT));
    }

    @Test
    public void gamepadTwoRbIsThePickerNotCollect() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.0);
        g.buttons[1] = GamepadInputs.RIGHT_BUMPER;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.02);
        assertFalse("intake is gamepad 1 only", r.down(Job.COLLECT));
        assertTrue(r.pressed(Job.PICK_NEXT));
        r.update(g, Phase.PLAY, TeleOpMode.MANUAL, 0.04);
        assertFalse("MANUAL has no picker", r.down(Job.PICK_NEXT));
    }

    @Test
    public void eitherPadWorksForTheFlywheelReverse() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        r.update(g, Phase.PLAY, TeleOpMode.AIM_ASSIST, 0.0);
        g.buttons[1] = GamepadInputs.B;
        r.update(g, Phase.PLAY, TeleOpMode.AIM_ASSIST, 0.02);
        assertTrue(r.down(Job.FLYWHEEL_BACK));
        assertTrue(r.pressed(Job.FLYWHEEL_BACK));
    }

    @Test
    public void triggersCountPastTheThreshold() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.0);
        g.rightTrigger[0] = 0.29;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.02);
        assertFalse(r.down(Job.SCORE_ASSIST));
        g.rightTrigger[0] = 0.31;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.04);
        assertTrue(r.down(Job.SCORE_ASSIST));
        assertFalse("RT is the score assist in AUTO_SCORE, not FIRE", r.down(Job.FIRE));
        r.update(g, Phase.PLAY, TeleOpMode.AIM_ASSIST, 0.06);
        assertTrue(r.down(Job.FIRE));
        g.rightTrigger[0] = Double.NaN;
        r.update(g, Phase.PLAY, TeleOpMode.AIM_ASSIST, 0.08);
        assertFalse("a NaN trigger reads released", r.down(Job.FIRE));
    }

    @Test
    public void aOneSecondHoldFiresOncePerHold() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        r.update(g, Phase.INIT, TeleOpMode.AUTO_SCORE, 0.0);
        g.buttons[0] = GamepadInputs.X;
        int fires = 0;
        for (int i = 1; i <= 150; i++) {
            r.update(g, Phase.INIT, TeleOpMode.AUTO_SCORE, i * 0.02);
            if (r.fired(Job.MODE_AIM_ASSIST)) {
                fires++;
                assertEquals(1.0, r.heldS(Job.MODE_AIM_ASSIST), 0.021);
            }
        }
        assertEquals(1, fires);
        g.buttons[0] = 0;
        r.update(g, Phase.INIT, TeleOpMode.AUTO_SCORE, 3.1);
        assertFalse(r.fired(Job.MODE_AIM_ASSIST));
    }

    @Test
    public void aDisconnectedPadReadsCenteredAndReleased() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        g.leftY[0] = -1.0;
        g.rightX[0] = 0.5;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.0);
        assertEquals(1.0, r.driveForward(), 0.0);
        assertEquals(-0.5, r.turnCcw(), 0.0);
        g.connected[0] = false;
        g.buttons[0] = GamepadInputs.RIGHT_BUMPER;
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.02);
        assertEquals(0.0, r.driveForward(), 0.0);
        assertEquals(0.0, r.turnCcw(), 0.0);
        assertFalse(r.down(Job.COLLECT));
    }

    @Test
    public void initAndPlayUseTheirOwnRows() {
        Bindings.Reader r = reader(OpMode.QB_TELEOP);
        GamepadInputs g = pads();
        r.update(g, Phase.INIT, TeleOpMode.AUTO_SCORE, 0.0);
        g.buttons[0] = GamepadInputs.DPAD_UP;
        r.update(g, Phase.INIT, TeleOpMode.AUTO_SCORE, 0.02);
        assertTrue(r.pressed(Job.COUNT_UP));
        assertFalse(r.down(Job.HAND_SHOT));
        r.update(g, Phase.PLAY, TeleOpMode.AUTO_SCORE, 0.04);
        assertTrue(r.down(Job.HAND_SHOT));
        assertFalse(r.down(Job.COUNT_UP));
        assertTrue(Arrays.asList(OpMode.values()).contains(r.opMode()));
    }

    /** Paths and the writer switch of the controls docs (M5-PLAN.md G26: {@code -Pqb.writeControls=true}). */
    static final class ControlsFiles {
        private ControlsFiles() {
        }

        /** True when the build passed {@code -Pqb.writeControls=true}. */
        static boolean writing() {
            return Boolean.getBoolean("qb.writeControls");
        }

        /** {@code code/docs/CONTROLS.md}. */
        static File controlsMd() {
            return new File(SimFiles.projectRoot().getParentFile(), "docs/CONTROLS.md");
        }

        /** {@code test/resources/controls/golden-sheet.txt}. */
        static File goldenSheet() {
            return new File(SimFiles.testResources(), "controls/golden-sheet.txt");
        }

        /** {@code test/resources/controls/starterbot-controls-f3ea8e6.json}. */
        static File starterBot() {
            return new File(SimFiles.testResources(), "controls/starterbot-controls-f3ea8e6.json");
        }

        static String read(File f) {
            return f.isFile() ? SimFiles.read(f) : "";
        }

        static void write(File f, String text) {
            try {
                f.getParentFile().mkdirs();
                Files.write(f.toPath(), text.getBytes(StandardCharsets.UTF_8));
            } catch (IOException e) {
                throw new UncheckedIOException(e);
            }
        }
    }
}
