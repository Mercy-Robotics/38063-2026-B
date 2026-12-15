package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Pinpoint;

/**
 * FL-16 Pinpoint Facts to {@code pinpointFacts} (M2-PLAN.md 3.3, 3.4; TEST-PLAN.md 8.4 FL-16). Card rows
 * {@code step,trial,key,value}, one answer per row; {@code key} is the section key it feeds:
 * <ul>
 *   <li>{@code firmware} (text) and {@code crcOn} (true or false): step 1.</li>
 *   <li>{@code resetMs}, {@code recalibrateMs} (ms per trial): step 2, Dists (10 ms bins).</li>
 *   <li>{@code headingAfterRecalibrate} ({@code kept} or {@code zeroed}), {@code writeDuringCalibrating}
 *   ({@code kept} or {@code dropped}), {@code afterPowerCycle} ({@code settingsKept} or {@code settingsLost}),
 *   {@code unplugWithCrc} ({@code badReadFault} or {@code zeroPose}): counts per answer (steps 3, 4, 5, 7).</li>
 *   <li>{@code turnDuringZeroDegPerDeg} (step 6, per trial): the mean.</li>
 *   <li>{@code s30}, {@code s150} (step 8, the hub IMU drift in deg; FIELDLAB writes {@code imuDriftDeg.s30}): the
 *   mean, under {@code imuDriftDeg}.</li>
 * </ul>
 * FIELDLAB's rows also carry (see {@link CardFormat}): a time with {@code noCalibratingSeen} appended (counted, warned)
 * or {@code timeout} (left out, warned); step 7 as counts ({@code badReadFault} and {@code zeroPose} keys with a count
 * value) or {@code unplugWithCrc} {@code skipped...}; answers such as {@code other <value>} (left out, warned); and the
 * {@link CardFormat#FL16_CONTEXT_KEYS} and {@code pinpointDriftDeg.<s>}, which are reported and never stored. Step 6's
 * rows hold the hand rate and the drift after the zero, not {@code turnDuringZeroDegPerDeg}: that key is stored only
 * from rows that name it.
 */
public final class Fl16Analyzer extends CardAnalyzer {
    private static final String[][] ANSWERS = {
            {Pinpoint.HEADING_AFTER_RECALIBRATE, Pinpoint.KEPT, Pinpoint.ZEROED},
            {Pinpoint.WRITE_DURING_CALIBRATING, Pinpoint.KEPT, Pinpoint.DROPPED},
            {Pinpoint.AFTER_POWER_CYCLE, Pinpoint.SETTINGS_KEPT, Pinpoint.SETTINGS_LOST},
            {Pinpoint.UNPLUG_WITH_CRC, Pinpoint.BAD_READ_FAULT, Pinpoint.ZERO_POSE}};

    @Override
    public String card() {
        return "FL-16";
    }

    @Override
    public String section() {
        return FieldLabKeys.PINPOINT_FACTS;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        String firmware = null;
        Boolean crc = null;
        Groups nums = new Groups();
        Map<String, Map<String, Integer>> counts = new LinkedHashMap<String, Map<String, Integer>>();
        long samples = 0;
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            for (int r = 0; r < t.rowCount(); r++) {
                String key = t.cell(r, "key");
                String value = t.cell(r, "value").trim();
                samples++;
                if (key.startsWith(Pinpoint.IMU_DRIFT_DEG + ".")) {
                    key = key.substring(Pinpoint.IMU_DRIFT_DEG.length() + 1);
                }
                if (key.equals(Pinpoint.FIRMWARE)) {
                    if (firmware != null && !firmware.equals(value)) {
                        c.warn("%s: firmware '%s' differs from '%s'; kept the first", run.name, value, firmware);
                    } else {
                        firmware = value;
                    }
                } else if (key.equals(Pinpoint.CRC_ON)) {
                    crc = truthy(value);
                } else if (key.equals(Pinpoint.RESET_MS) || key.equals(Pinpoint.RECALIBRATE_MS)
                        || key.equals(Pinpoint.TURN_DURING_ZERO) || key.equals(Pinpoint.S30)
                        || key.equals(Pinpoint.S150)) {
                    String[] parts = value.split("\\s+", 2);
                    double v;
                    try {
                        v = Double.parseDouble(parts[0]);
                    } catch (NumberFormatException e) {
                        c.warn("%s: step %s %s '%s' is not a number; left out", run.name, t.cell(r, "step"), key,
                                value);
                        samples--;
                        continue;
                    }
                    if (parts.length > 1) {
                        c.warn("%s: step %s %s %s noted '%s'", run.name, t.cell(r, "step"), key, parts[0], parts[1]);
                    }
                    nums.add(key, v);
                } else if (key.equals(Pinpoint.BAD_READ_FAULT) || key.equals(Pinpoint.ZERO_POSE)) {
                    // Step 7 as counts over the pull (FIELDLAB): add them to unplugWithCrc.
                    long n;
                    try {
                        n = Long.parseLong(value);
                    } catch (NumberFormatException e) {
                        c.warn("%s: %s count '%s' is not a whole number; left out", run.name, key, value);
                        samples--;
                        continue;
                    }
                    Map<String, Integer> m = answerCounts(counts, Pinpoint.UNPLUG_WITH_CRC);
                    m.put(key, m.get(key) + (int) n);
                } else if (Arrays.asList(CardFormat.FL16_CONTEXT_KEYS).contains(key)
                        || key.startsWith(CardFormat.FL16_PINPOINT_DRIFT_DEG + ".")) {
                    samples--;
                    if (key.equals(CardFormat.FL16_ERROR)) {
                        c.warn("%s: step %s threw %s", run.name, t.cell(r, "step"), value);
                    } else if (key.equals(CardFormat.FL16_MOVED) && truthy(value)) {
                        c.warn("%s: the robot moved during the step 8 drift run: imuDriftDeg is suspect", run.name);
                    } else {
                        c.say("context step %s trial %s %s: %s", t.cell(r, "step"), t.cell(r, "trial"), key, value);
                    }
                } else {
                    String[] a = answers(key);
                    if (a == null) {
                        c.warn("%s: key '%s' unknown; ignored", run.name, key);
                        samples--;
                        continue;
                    }
                    if (!value.equals(a[1]) && !value.equals(a[2])) {
                        c.warn("%s: %s answer '%s' is not %s or %s; ignored", run.name, key, value, a[1], a[2]);
                        samples--;
                        continue;
                    }
                    Map<String, Integer> m = answerCounts(counts, key);
                    m.put(value, m.get(value) + 1);
                }
            }
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        if (firmware != null) {
            out.put(Pinpoint.FIRMWARE, firmware);
            c.say("firmware: %s", firmware);
        }
        if (crc != null) {
            out.put(Pinpoint.CRC_ON, crc);
            c.say("crcOn: %s", crc);
        }
        for (String k : new String[]{Pinpoint.RESET_MS, Pinpoint.RECALIBRATE_MS}) {
            if (nums.map.containsKey(k)) {
                put(out, k, dist(c, k, nums.get(k), FieldLabKeys.SLOW_BIN_MS, FieldLabKeys.SLOW_BINS));
            }
        }
        for (String[] a : ANSWERS) {
            Map<String, Integer> m = counts.get(a[0]);
            if (m == null) {
                continue;
            }
            Map<String, Object> o = obj();
            for (Map.Entry<String, Integer> e : m.entrySet()) {
                o.put(e.getKey(), FieldLabJson.count(e.getValue()));
            }
            out.put(a[0], o);
            c.say("%s: %s", a[0], m);
            if (a[0].equals(Pinpoint.UNPLUG_WITH_CRC) && m.get(Pinpoint.ZERO_POSE) > 0) {
                c.warn("unplugWithCrc: %d zero poses with CRC on (expected FAULT_BAD_READ only)",
                        m.get(Pinpoint.ZERO_POSE));
            }
        }
        if (nums.map.containsKey(Pinpoint.TURN_DURING_ZERO)) {
            Samples s = nums.get(Pinpoint.TURN_DURING_ZERO);
            double mean = org.firstinspires.ftc.shared.fieldmath.Stats.mean(s.values, s.n);
            out.put(Pinpoint.TURN_DURING_ZERO, FieldLabJson.ratio(mean));
            c.say("turnDuringZeroDegPerDeg: %s (mean of %d)", fmt(mean), s.n);
        }
        Map<String, Object> drift = obj();
        for (String k : new String[]{Pinpoint.S30, Pinpoint.S150}) {
            if (nums.map.containsKey(k)) {
                Samples s = nums.get(k);
                double mean = org.firstinspires.ftc.shared.fieldmath.Stats.mean(s.values, s.n);
                drift.put(k, FieldLabJson.ratio(mean));
                c.say("imuDriftDeg.%s: %s", k, fmt(mean));
            }
        }
        if (!drift.isEmpty()) {
            out.put(Pinpoint.IMU_DRIFT_DEG, drift);
        }
        return out;
    }

    private static Map<String, Integer> answerCounts(Map<String, Map<String, Integer>> counts, String key) {
        Map<String, Integer> m = counts.get(key);
        if (m == null) {
            String[] a = answers(key);
            m = new LinkedHashMap<String, Integer>();
            m.put(a[1], 0);
            m.put(a[2], 0);
            counts.put(key, m);
        }
        return m;
    }

    private static String[] answers(String key) {
        for (String[] a : ANSWERS) {
            if (a[0].equals(key)) {
                return a;
            }
        }
        return null;
    }
}
