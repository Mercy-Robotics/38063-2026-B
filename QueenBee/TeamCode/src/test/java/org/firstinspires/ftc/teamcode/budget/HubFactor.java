package org.firstinspires.ftc.teamcode.budget;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.shared.bench.BenchRunner;
import org.firstinspires.ftc.shared.bench.Kernels;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;

/**
 * The hub factor F: hub ns / laptop ns for the same {@code shared/bench} kernel. FieldLab FL-03 stores the hub ns; the
 * laptop ns are timed in the same run, because F depends on the laptop. Each budget section uses its closest kernels, or the
 * median F. Until FL-03 runs, F = 8 [est] and no kernel is timed.
 */
public final class HubFactor {
    public static final double F_EST = 8.0;
    public static final int LAPTOP_RUNS = 3;

    /** Each budget family's kernels. */
    public enum Family {
        SHOT("K1", "K3"), FUSION("K2"), PLANNER("K5"), OTHER;

        final String[] kernels;

        Family(String... kernels) {
            this.kernels = kernels;
        }
    }

    public final boolean measured;
    /** Where F came from, for the report. */
    public final String source;
    private final Map<String, Double> hubNs;
    private final Map<String, Double> laptopNs;
    private final double[] family = new double[Family.values().length];

    private HubFactor(boolean measured, String source, Map<String, Double> hubNs, Map<String, Double> laptopNs) {
        this.measured = measured;
        this.source = source;
        this.hubNs = hubNs;
        this.laptopNs = laptopNs;
        double median = measured ? median() : F_EST;
        for (Family f : Family.values()) {
            family[f.ordinal()] = measured ? familyF(f, median) : F_EST;
        }
    }

    public static HubFactor estimated(String why) {
        return new HubFactor(false, "F = 8 [est] (" + why + ")", new LinkedHashMap<>(), new LinkedHashMap<>());
    }

    /** From {@code data/fieldlab.json}. */
    public static HubFactor load() {
        File f = FieldLabData.find();
        if (f == null) {
            return estimated("data/fieldlab.json not found");
        }
        try {
            return of(FieldLabData.load(f));
        } catch (Exception e) {
            return estimated("data/fieldlab.json unreadable: " + e.getMessage());
        }
    }

    /** Times the kernels the data names on this laptop. */
    public static HubFactor of(FieldLabData data) {
        FieldLabData.Section cpu = data == null ? null : data.section(FieldLabKeys.CPU_FACTOR);
        FieldLabData.Section hub = cpu == null ? null : cpu.child(FieldLabKeys.Cpu.HUB_NS_PER_CALL);
        if (hub == null) {
            return estimated("no cpuFactor in data/fieldlab.json");
        }
        Map<String, Double> hubNs = new LinkedHashMap<>();
        for (String k : FieldLabKeys.Cpu.KERNELS) {
            double v = hub.number(k);
            if (v > 0) {
                hubNs.put(k, v);
            }
        }
        if (hubNs.isEmpty()) {
            return estimated("cpuFactor.hubNsPerCall holds no kernel");
        }
        Map<String, Double> laptopNs = new LinkedHashMap<>();
        for (String k : hubNs.keySet()) {
            laptopNs.put(k, laptopNsPerCall(k));
        }
        return of(hubNs, laptopNs, cpu.source() + "; laptop ns timed in this run");
    }

    /** From ns per call by kernel id. */
    public static HubFactor of(Map<String, Double> hubNsPerCall, Map<String, Double> laptopNsPerCall, String source) {
        Map<String, Double> hub = new LinkedHashMap<>();
        Map<String, Double> lap = new LinkedHashMap<>();
        for (Map.Entry<String, Double> e : hubNsPerCall.entrySet()) {
            Double l = laptopNsPerCall.get(e.getKey());
            if (l != null && l > 0 && e.getValue() > 0) {
                hub.put(e.getKey(), e.getValue());
                lap.put(e.getKey(), l);
            }
        }
        if (hub.isEmpty()) {
            return estimated("no kernel has both hub and laptop ns");
        }
        return new HubFactor(true, "F measured (" + source + ")", hub, lap);
    }

    private static double laptopNsPerCall(String id) {
        BenchRunner.Result r = BenchRunner.run(Kernels.byId(id), LAPTOP_RUNS, null);
        if (!r.checksumsOk()) {
            throw new IllegalStateException(id + " checksum differs on this laptop: the kernel is not the hub's work");
        }
        return r.medianNsPerCall();
    }

    public double f(Family f) {
        return family[f.ordinal()];
    }

    /** NaN when the kernel is not measured. */
    public double kernelF(String id) {
        Double h = hubNs.get(id);
        Double l = laptopNs.get(id);
        return h == null || l == null ? Double.NaN : h / l;
    }

    public List<String> kernels() {
        return new ArrayList<>(hubNs.keySet());
    }

    private double familyF(Family f, double median) {
        double h = 0;
        double l = 0;
        for (String k : f.kernels) {
            if (hubNs.containsKey(k)) {
                h += hubNs.get(k);
                l += laptopNs.get(k);
            }
        }
        return l > 0 ? h / l : median;
    }

    private double median() {
        double[] v = new double[hubNs.size()];
        int i = 0;
        for (String k : hubNs.keySet()) {
            v[i++] = kernelF(k);
        }
        Arrays.sort(v);
        int n = v.length;
        return n % 2 == 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
    }

    /** One line per kernel and family, for the report. */
    public String describe() {
        StringBuilder b = new StringBuilder(source).append('\n');
        for (String k : hubNs.keySet()) {
            b.append(String.format(Locale.ROOT, "- %s: hub %.0f ns, laptop %.0f ns, F %.2f%n", k, hubNs.get(k),
                    laptopNs.get(k), kernelF(k)));
        }
        for (Family f : Family.values()) {
            b.append(String.format(Locale.ROOT, "- %s: F %.2f%n", f.name().toLowerCase(Locale.ROOT), f(f)));
        }
        return b.toString();
    }
}
