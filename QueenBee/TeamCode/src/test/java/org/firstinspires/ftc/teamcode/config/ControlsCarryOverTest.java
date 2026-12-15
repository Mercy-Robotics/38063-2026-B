package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings.Control;
import org.firstinspires.ftc.teamcode.config.Bindings.OpMode;
import org.firstinspires.ftc.teamcode.config.Bindings.Pad;
import org.firstinspires.ftc.teamcode.config.Bindings.Phase;
import org.firstinspires.ftc.teamcode.config.Bindings.Row;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The StarterBot layout is kept (PORT-MAP.md 6.1, 6.8; M5-PLAN.md G27). A frozen copy of the StarterBot table
 * ({@code controls/starterbot-controls-f3ea8e6.json}, transcribed once from the read-only team repo) is checked against
 * {@link Bindings}: every StarterBot control has a row with the same place and kind of job (or a reason); a new job uses
 * only D-pad left, D-pad right, the stick presses, or a gamepad 2 control the StarterBot leaves free (or carries a reason);
 * every changed row carries a reason.
 */
public class ControlsCarryOverTest {
    static final Set<Control> FREE = EnumSet.of(Control.DPAD_LEFT, Control.DPAD_RIGHT, Control.LEFT_STICK_BUTTON,
            Control.RIGHT_STICK_BUTTON);

    /** One frozen StarterBot row. */
    static final class SbRow {
        final String opMode;
        final Phase phase;
        final Control control;
        final Pad pad;
        final String kind;
        final String job;

        SbRow(String opMode, Phase phase, Control control, Pad pad, String kind, String job) {
            this.opMode = opMode;
            this.phase = phase;
            this.control = control;
            this.pad = pad;
            this.kind = kind;
            this.job = job;
        }

        @Override
        public String toString() {
            return opMode + " " + phase + " " + control + " " + pad + " " + kind + ": " + job;
        }
    }

    static final Pattern ROW = Pattern.compile("\\{\"opMode\": \"([^\"]+)\", \"phase\": \"(\\w+)\", \"control\": \"(\\w+)\","
            + " \"pad\": \"(\\w+)\", \"kind\": \"(\\w+)\", \"job\": \"([^\"]+)\"\\}");

    static List<SbRow> frozen() {
        String text = BindingsTest.ControlsFiles.read(BindingsTest.ControlsFiles.starterBot());
        assertTrue("the frozen table names its commit", text.contains("\"commit\": \"f3ea8e6\""));
        List<SbRow> out = new ArrayList<>();
        Matcher m = ROW.matcher(text);
        while (m.find()) {
            String c = m.group(3);
            Control control = c.equals("BACK") ? Control.VIEW : c.equals("START") ? Control.MENU : Control.valueOf(c);
            out.add(new SbRow(m.group(1), Phase.valueOf(m.group(2)), control, Pad.valueOf(m.group(4)), m.group(5),
                    m.group(6)));
        }
        return out;
    }

    /** The Queen Bee OpModes and modes a StarterBot OpMode maps to. */
    static List<Object[]> targets(String sbOpMode) {
        List<Object[]> t = new ArrayList<>();
        if (sbOpMode.equals("BioBuzzRobot")) {
            t.add(new Object[]{OpMode.QB_TELEOP, TeleOpMode.AUTO_SCORE});
            t.add(new Object[]{OpMode.QB_TELEOP, TeleOpMode.AIM_ASSIST});
        } else {
            t.add(new Object[]{OpMode.QB_TELEOP, TeleOpMode.MANUAL});
            t.add(new Object[]{OpMode.QB_MANUAL_TELEOP, TeleOpMode.MANUAL});
        }
        return t;
    }

    static Row find(OpMode o, Phase ph, TeleOpMode m, Control c) {
        for (Row r : Bindings.rows(o, ph)) {
            if (r.in(m) && r.control == c && r.pad.covers(0)) {
                return r;
            }
        }
        return null;
    }

    static String kindClass(String kind) {
        return kind.equals("AXIS") ? "axis" : kind.equals("PRESS") ? "press" : "hold";
    }

    static String kindClass(Bindings.Kind k) {
        return k == Bindings.Kind.AXIS ? "axis" : k == Bindings.Kind.PRESS ? "press" : "hold";
    }

    @Test
    public void theFrozenTableIsComplete() {
        List<SbRow> rows = frozen();
        assertEquals(31, rows.size());
    }

    @Test
    public void everyStarterBotControlKeepsItsPlaceAndKindOrSaysWhy() {
        List<String> bad = new ArrayList<>();
        for (SbRow sb : frozen()) {
            for (Object[] t : targets(sb.opMode)) {
                OpMode o = (OpMode) t[0];
                TeleOpMode m = (TeleOpMode) t[1];
                if (sb.phase == Phase.INIT && o != OpMode.QB_TELEOP) {
                    continue;
                }
                Row r = find(o, sb.phase, m, sb.control);
                if (r == null) {
                    bad.add(sb + " has no row in " + o + " " + m);
                    continue;
                }
                if (r.starterBot.isEmpty()) {
                    bad.add(r + " replaces a StarterBot job but names none");
                }
                boolean sameKind = kindClass(sb.kind).equals(kindClass(r.kind));
                boolean samePad = sb.pad == r.pad;
                if ((!sameKind || !samePad) && r.reason.isEmpty()) {
                    bad.add(r + " changed the " + (sameKind ? "pad" : "kind") + " of " + sb + " without a reason");
                }
            }
        }
        assertEquals(String.join("\n", bad), 0, bad.size());
    }

    @Test
    public void theStarterBotColumnQuotesTheFrozenJob() {
        List<SbRow> frozen = frozen();
        List<String> bad = new ArrayList<>();
        for (Row r : Bindings.rows()) {
            if (r.starterBot.isEmpty() || r.opMode == OpMode.QB_AUTO) {
                continue;
            }
            boolean found = false;
            for (SbRow sb : frozen) {
                found |= sb.control == r.control && sb.phase == r.phase && sb.job.equals(r.starterBot);
            }
            if (!found) {
                bad.add(r + " quotes \"" + r.starterBot + "\", which is no StarterBot job on that control");
            }
        }
        assertEquals(String.join("\n", bad), 0, bad.size());
    }

    @Test
    public void newJobsUseFreeControlsOrSayWhy() {
        List<SbRow> frozen = frozen();
        List<String> bad = new ArrayList<>();
        for (Row r : Bindings.rows()) {
            if (r.opMode == OpMode.QB_AUTO) {
                continue;
            }
            for (TeleOpMode m : TeleOpMode.values()) {
                if (!r.in(m) || (r.opMode == OpMode.QB_MANUAL_TELEOP && m != TeleOpMode.MANUAL)) {
                    continue;
                }
                // INIT rows do not depend on the mode: the QB TeleOp INIT is the competition TeleOp's INIT
                String sbOpMode = m != TeleOpMode.MANUAL || (r.phase == Phase.INIT && r.opMode == OpMode.QB_TELEOP)
                        ? "BioBuzzRobot" : "Manual TeleOp";
                boolean used = false;
                for (SbRow sb : frozen) {
                    used |= sb.opMode.equals(sbOpMode) && sb.phase == r.phase && sb.control == r.control
                            && (r.pad.covers(0) || sb.pad == Pad.EITHER);
                }
                if (used) {
                    continue;
                }
                boolean free = (r.phase == Phase.PLAY && FREE.contains(r.control)) || r.pad == Pad.TWO;
                if (!free && r.reason.isEmpty()) {
                    bad.add(r + " is a new job on a control the StarterBot uses or did not leave free, without a reason");
                }
                if (!r.starterBot.isEmpty() && r.opMode == OpMode.QB_TELEOP && r.phase == Phase.PLAY) {
                    bad.add(r + " is a new job but quotes a StarterBot job");
                }
            }
        }
        assertEquals(String.join("\n", bad), 0, bad.size());
    }
}
