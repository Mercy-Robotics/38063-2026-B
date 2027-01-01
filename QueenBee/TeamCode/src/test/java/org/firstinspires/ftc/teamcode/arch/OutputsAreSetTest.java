package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** An output field that a hardware class reads must be set somewhere by robot code, or the device never gets it. */
public class OutputsAreSetTest {
    /** Being wired on the front-range branch; remove once it merges. */
    private static final List<String> KNOWN = Arrays.asList("WallSensorOutputs.frontArmed",
            "WallSensorOutputs.docking");

    private static final Pattern FIELD = Pattern.compile(
            "(?m)^    public (?!static|transient)(?:final )?[\\w\\[\\]]+ (\\w+)\\s*(?:=[^;(]*)?;");

    @Test
    public void everyOutputTheHardwareReadsIsSetByRobotCode() {
        List<JavaFile> all = SourceScan.javaFiles(SourceScan.teamMainDir());
        Set<String> unset = new LinkedHashSet<>();
        int read = 0;
        for (JavaFile type : all) {
            if (!type.pkg.equals("io") || !type.name.endsWith("Outputs") || type.name.equals("Outputs")) {
                continue;
            }
            // DriveOutputs -> drive, GamepadOutputs -> gamepad: the group's name in Outputs
            String group = type.name.substring(0, type.name.length() - "Outputs".length());
            group = Character.toLowerCase(group.charAt(0)) + group.substring(1);
            group = group.equals("wallSensor") ? "walls" : group;
            Matcher field = FIELD.matcher(type.code);
            while (field.find()) {
                String name = field.group(1);
                boolean hardwareReads = false;
                boolean robotSets = false;
                for (JavaFile f : all) {
                    String who = receivers(f, type.name, group);
                    if (f.pkg.startsWith("io/hardware")) {
                        hardwareReads |= found(f, who + "\\." + name + "\\b");
                    } else if (!f.pkg.startsWith("io")) {
                        robotSets |= found(f, who + "\\." + name + "\\s*(\\[[^\\]]*\\]\\s*)?([-+|&]?=(?!=)|\\+\\+)")
                                || found(f, "Arrays\\.fill\\(\\s*" + who + "\\." + name + "\\b");
                    }
                }
                // the class's own setters count too, but not its safe defaults, resets, copy, and log read
                String own = type.code.replaceAll("(?s)void (safe|read|zero|resetOpMode|copyFrom)\\([^)]*\\) \\{.*?\\n    \\}", "");
                robotSets |= Pattern.compile("(?m)^        (this\\.)?" + name + "(\\[[^\\]]*\\])? = ").matcher(own)
                        .find();
                if (hardwareReads) {
                    read++;
                    if (!robotSets) {
                        unset.add(type.name + "." + name);
                    }
                }
            }
        }
        assertTrue("the scan finds the hardware reads: " + read, read > 10);
        unset.removeAll(KNOWN);
        assertEquals("read by a hardware class, never set by robot code", "[]", unset.toString());
    }

    /** The ways {@code f} names an object of {@code type}: its variables, and the group in {@code Outputs}. */
    private static String receivers(JavaFile f, String type, String group) {
        StringBuilder who = new StringBuilder("(?:\\boutputs\\.").append(group).append("|\\bout\\.").append(group);
        Matcher m = Pattern.compile("\\b" + type + "\\s+(\\w+)\\b").matcher(f.code);
        while (m.find()) {
            who.append("|\\b").append(m.group(1));
        }
        return who.append(')').toString();
    }

    private static boolean found(JavaFile f, String regex) {
        return Pattern.compile(regex).matcher(f.code).find();
    }
}
