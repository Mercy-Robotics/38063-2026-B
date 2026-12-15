package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.PrintStream;
import java.io.Writer;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Meta;
import org.firstinspires.ftc.shared.fieldmath.FieldLabWriter;

/**
 * The FieldLab analysis command (M2-PLAN.md 5.1, G22; FIELDLAB-RUNBOOK.md 7), run by {@code tools/fieldlab/analyze.py}:
 *
 * <pre>
 * FieldLabAnalyze --card FL-xx --runs &lt;folder&gt; [--runs &lt;folder&gt; ...] --date &lt;yyyy-mm-dd&gt; --by &lt;initials&gt;
 *                 --field &lt;label&gt; [--data &lt;fieldlab.json&gt;] [--dry-run] [--preview &lt;file&gt;]
 * </pre>
 *
 * Reads every {@code FL-xx_<yyyymmdd>_<run>.csv} of the card in the folders (and the card's laptop files), runs the
 * card's analyzer, builds the section with its {@code meta} (the raw files' names and SHA-256; the files stay outside the
 * repo, G14), and puts it into {@code data/fieldlab.json} through {@link FieldLabWriter}, which keeps every other byte.
 * {@code --dry-run} prints the section and writes nothing to the data file; {@code --preview} also writes the would-be
 * file elsewhere (analyze.py checks it with schema.py). Exit 0 on success, 1 on a bad argument or input.
 */
public final class FieldLabAnalyze {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final Pattern DATE = Pattern.compile("\\d{4}-\\d{2}-\\d{2}");
    private static final Pattern INITIALS = Pattern.compile("[A-Z]{2,3}");
    private static final Pattern LABEL = Pattern.compile("[A-Za-z0-9][A-Za-z0-9_-]{0,31}");
    private static final Pattern METHOD = Pattern.compile("FL-\\d\\d/\\d+");

    private FieldLabAnalyze() {
    }

    /** The analyzer of a card, or null. */
    public static CardAnalyzer analyzer(String card) {
        if ("FL-01".equals(card)) {
            return new Fl01Analyzer();
        } else if ("FL-02".equals(card)) {
            return new Fl02Analyzer();
        } else if ("FL-03".equals(card)) {
            return new Fl03Analyzer();
        } else if ("FL-09".equals(card)) {
            return new Fl09Analyzer();
        } else if ("FL-10".equals(card)) {
            return new Fl10Analyzer();
        } else if ("FL-15".equals(card)) {
            return new Fl15Analyzer();
        } else if ("FL-16".equals(card)) {
            return new Fl16Analyzer();
        }
        return null;
    }

    public static void main(String[] args) {
        System.exit(run(args, System.out));
    }

    /** Runs the command; returns the exit code. Messages go to {@code out}. */
    public static int run(String[] args, PrintStream out) {
        try {
            return runOrThrow(args, out);
        } catch (IllegalArgumentException e) {
            out.println("error: " + e.getMessage());
            return 1;
        } catch (IOException e) {
            out.println("error: " + e.getMessage());
            return 1;
        }
    }

    static final class Args {
        String card;
        final List<File> runs = new ArrayList<File>();
        String date;
        String by;
        String field;
        File data;
        boolean dryRun;
        File preview;
    }

    static Args parse(String[] args) {
        Args a = new Args();
        for (int i = 0; i < args.length; i++) {
            String k = args[i];
            if (k.equals("--dry-run")) {
                a.dryRun = true;
                continue;
            }
            if (i + 1 >= args.length) {
                throw new IllegalArgumentException(k + " needs a value");
            }
            String v = args[++i];
            if (k.equals("--card")) {
                a.card = v;
            } else if (k.equals("--runs")) {
                a.runs.add(new File(v));
            } else if (k.equals("--date")) {
                a.date = v;
            } else if (k.equals("--by")) {
                a.by = v;
            } else if (k.equals("--field")) {
                a.field = v;
            } else if (k.equals("--data")) {
                a.data = new File(v);
            } else if (k.equals("--preview")) {
                a.preview = new File(v);
            } else {
                throw new IllegalArgumentException("unknown argument " + k + " (--card, --runs, --date, --by, --field, "
                        + "--data, --dry-run)");
            }
        }
        if (a.card == null || analyzer(a.card) == null) {
            throw new IllegalArgumentException("--card must be one of FL-01, FL-02, FL-03, FL-09, FL-10, FL-15, FL-16");
        }
        if (a.runs.isEmpty()) {
            throw new IllegalArgumentException("--runs <folder> is needed (repeat it for more folders)");
        }
        if (a.date == null || !DATE.matcher(a.date).matches()) {
            throw new IllegalArgumentException("--date must be an ISO date (yyyy-mm-dd)");
        }
        if (a.by == null || !INITIALS.matcher(a.by).matches()) {
            throw new IllegalArgumentException("--by must be 2 or 3 capital initials (never a name or an address)");
        }
        if (a.field == null || !LABEL.matcher(a.field).matches()) {
            throw new IllegalArgumentException("--field must be a short label such as shop (letters, digits, - and _)");
        }
        return a;
    }

    @SuppressWarnings("unchecked")
    static int runOrThrow(String[] argv, PrintStream out) throws IOException {
        Args a = parse(argv);
        CardAnalyzer an = analyzer(a.card);
        // The card files, sorted by name; the same file reached twice is read once.
        List<File> files = new ArrayList<File>();
        Map<String, File> extraFiles = new LinkedHashMap<String, File>();
        for (File dir : a.runs) {
            File[] list = dir.listFiles();
            if (list == null) {
                throw new IllegalArgumentException("--runs " + dir.getPath() + " is not a folder");
            }
            Arrays.sort(list);
            for (File f : list) {
                if (f.isFile() && CardFormat.matches(a.card, f.getName())) {
                    files.add(f);
                }
                for (String extra : an.extraFiles()) {
                    if (f.isFile() && f.getName().equals(extra)) {
                        if (extraFiles.containsKey(extra)) {
                            throw new IllegalArgumentException(extra + " is in more than one --runs folder");
                        }
                        extraFiles.put(extra, f);
                    }
                }
            }
        }
        if (files.isEmpty()) {
            throw new IllegalArgumentException("no " + a.card + "_<yyyymmdd>_<run>.csv file in the --runs folders");
        }
        Collections.sort(files, new Comparator<File>() {
            @Override
            public int compare(File x, File y) {
                return x.getName().compareTo(y.getName());
            }
        });
        List<CardRun> runs = new ArrayList<CardRun>();
        List<String> warnings = new ArrayList<String>();
        java.util.Set<String> hashes = new java.util.TreeSet<String>();
        for (File f : files) {
            CardRun r = CardRun.read(f);
            if (!hashes.add(r.sha256)) {
                warnings.add(f.getName() + ": the same file twice; read once");
                continue;
            }
            if (!CardFormat.columnsMatch(a.card, r.table)) {
                throw new IllegalArgumentException(f.getName() + ": columns " + Arrays.toString(r.table.columns())
                        + " are not " + a.card + "'s " + Arrays.toString(CardFormat.columns(a.card)));
            }
            List<String> missing = CardFormat.missingHeader(a.card, r.table.header());
            if (!missing.isEmpty()) {
                warnings.add(f.getName() + ": header lacks " + missing);
            }
            String dropped = r.table.header(CardFormat.H_DROPPED_ROWS);
            if (dropped != null && !dropped.isEmpty() && !dropped.equals("0")) {
                warnings.add(f.getName() + ": " + dropped + " rows lost to a full buffer on the hub");
            }
            String end = r.table.header(CardFormat.H_END);
            if (end != null && !end.isEmpty() && !end.equals(CardFormat.H_END_DONE)) {
                warnings.add(f.getName() + ": the run ended early (" + end + ")");
            }
            runs.add(r);
        }
        Map<String, CardRun> extras = new LinkedHashMap<String, CardRun>();
        for (Map.Entry<String, File> e : extraFiles.entrySet()) {
            extras.put(e.getKey(), CardRun.read(e.getValue()));
        }
        File data = a.data != null ? a.data : FieldLabData.find();
        if (data == null || !data.isFile()) {
            throw new IllegalArgumentException("no data/fieldlab.json found (run from code/, or pass --data)");
        }
        String text = new String(CardRun.readBytes(data), UTF8);
        FieldLabData parsed = FieldLabData.parse(text);
        Map<String, Object> values = (Map<String, Object>) parsed.root().get(FieldLabKeys.VALUES);
        Object old = values.get(an.section());
        CardAnalyzer.Context c = new CardAnalyzer.Context(runs, extras,
                old instanceof Map ? (Map<String, Object>) old : null);
        c.warnings.addAll(warnings);
        Map<String, Object> body = an.analyze(c);
        Map<String, Object> section = new LinkedHashMap<String, Object>();
        section.put(Meta.KEY, meta(a, runs, extras, c));
        section.putAll(body);
        FieldLabWriter.Result result = FieldLabWriter.replace(text, an.section(), section);

        out.println("FieldLab " + a.card + " -> " + an.section() + ": " + runs.size() + " card files, " + c.samples
                + " samples");
        for (String line : c.report) {
            out.println("  " + line);
        }
        for (String w : c.warnings) {
            out.println("WARN " + w);
        }
        String changes = result.report();
        if (!changes.isEmpty()) {
            out.println("Changes against " + data.getName() + ":");
            for (String line : changes.split("\n")) {
                out.println("  " + line);
            }
        }
        if (a.preview != null) {
            write(a.preview, result.text);
        }
        if (a.dryRun) {
            out.println("\"" + an.section() + "\": " + FieldLabJson.write(section));
            out.println("dry run: " + data.getPath() + " not written");
            return 0;
        }
        write(data, result.text);
        out.println("wrote " + an.section() + " into " + data.getPath());
        return 0;
    }

    private static Map<String, Object> meta(Args a, List<CardRun> runs, Map<String, CardRun> extras,
            CardAnalyzer.Context c) {
        Map<String, Object> m = new LinkedHashMap<String, Object>();
        m.put(Meta.DATE, a.date);
        m.put(Meta.BY, a.by);
        m.put(Meta.FIELD, a.field);
        String method = same(runs, CardFormat.H_METHOD, c);
        if (method == null || !METHOD.matcher(method).matches() || !method.startsWith(a.card + "/")) {
            if (method != null) {
                c.warn("header method '%s' is not %s/N; recorded %s/1", method, a.card, a.card);
            }
            method = a.card + "/1";
        }
        m.put(Meta.METHOD, method);
        m.put(Meta.SDK, orUnknown(same(runs, CardFormat.H_SDK, c)));
        m.put(Meta.HUB, orUnknown(same(runs, CardFormat.H_HUB, c)));
        m.put(Meta.FIELDLAB, orUnknown(same(runs, CardFormat.H_FIELDLAB, c)));
        m.put(Meta.SAMPLES, FieldLabJson.count(c.samples));
        List<CardRun> all = new ArrayList<CardRun>(runs);
        all.addAll(extras.values());
        Collections.sort(all, new Comparator<CardRun>() {
            @Override
            public int compare(CardRun x, CardRun y) {
                return x.name.compareTo(y.name);
            }
        });
        List<Object> raw = new ArrayList<Object>();
        for (CardRun r : all) {
            Map<String, Object> o = new LinkedHashMap<String, Object>();
            o.put(Meta.RAW_FILE, r.name);
            o.put(Meta.RAW_SHA256, r.sha256);
            raw.add(o);
        }
        m.put(Meta.RAW, raw);
        return m;
    }

    /** A header value all files agree on (the first, with a warning naming the others), or null. */
    private static String same(List<CardRun> runs, String key, CardAnalyzer.Context c) {
        String v = null;
        for (CardRun r : runs) {
            String x = r.table.header(key);
            if (x == null || x.isEmpty()) {
                continue;
            }
            if (v == null) {
                v = x;
            } else if (!v.equals(x)) {
                c.warn("%s: header %s '%s' differs from '%s'; recorded '%s'", r.name, key, x, v, v);
            }
        }
        return v;
    }

    private static String orUnknown(String s) {
        return s == null ? "unknown" : s.replace("@", "");
    }

    private static void write(File f, String text) throws IOException {
        Writer w = new OutputStreamWriter(new FileOutputStream(f), UTF8);
        try {
            w.write(text);
        } finally {
            w.close();
        }
    }
}
