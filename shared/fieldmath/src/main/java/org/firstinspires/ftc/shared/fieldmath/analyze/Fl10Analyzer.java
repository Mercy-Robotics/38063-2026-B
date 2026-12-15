package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Hive;

/**
 * FL-10 HIVE Tags to {@code hiveTags} (M2-PLAN.md 3.3, 3.4, 5.1, G9), through {@link TagSolve}. Reads the card rows
 * {@code pose,hive,hiveState,frame,readNs,frameKey,id,camX,camY,camZ,camRoll,camPitch,camYaw} and the three laptop
 * files typed from the tape sheet: {@link #POSES} {@code pose,hive,hiveState,dxMm,dyMm,headingDeg}, {@link #CAMERA}
 * {@code forwardMm,leftMm,upMm,pitchDeg,rollDeg,yawDeg}, {@link #TAPE} {@code hive,hiveState,id,dxMm,dyMm,zMm}.
 * <ul>
 *   <li>Per HIVE, state, and tag id: {@code alongMm}, {@code outMm}, {@code zMm} (whole mm), {@code normalPitchDeg},
 *   {@code views}, {@code residualMm}.</li>
 *   <li>{@code rowFit}: {@code tagRowUp} and {@code tagRowDown} as [out, z], the mean over every tag of the raised
 *   (lowered) CELL in its state, both HIVEs; {@code offsetAlong} as [inner, outer]: per CELL row of 4 tags, the inner
 *   and outer pairs' distance from the row's center, averaged over rows. A row the views never saw is left out of
 *   {@code rowFit} (emit.py keeps that key's [MEASURE] default) and warned.</li>
 *   <li>{@code idOrder}: per CELL, the ids from -along to +along. {@code tapeCheckMm}: |solved - tape| per taped tag
 *   (1 mm bins); warns over {@link #TAPE_LIMIT_MM} [est]. {@code mount}: the solved mount (yaw, forward, left; the rest
 *   taped).</li>
 * </ul>
 */
public final class Fl10Analyzer extends CardAnalyzer {
    public static final String POSES = "FL-10_poses.csv";
    public static final String CAMERA = "FL-10_camera.csv";
    public static final String TAPE = "FL-10_tape.csv";
    /** A tag more than this from its tape check is a warning (TEST-PLAN.md 8.4, M2-PLAN.md 1.2) [est]. */
    public static final double TAPE_LIMIT_MM = 10.0;

    @Override
    public String card() {
        return "FL-10";
    }

    @Override
    public String section() {
        return FieldLabKeys.HIVE_TAGS;
    }

    @Override
    public String[] extraFiles() {
        return new String[]{POSES, CAMERA, TAPE};
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        CardRun posesFile = need(c, POSES);
        CardRun cameraFile = need(c, CAMERA);
        Map<String, double[]> poses = new LinkedHashMap<String, double[]>();
        CsvTable pt = posesFile.table;
        for (int r = 0; r < pt.rowCount(); r++) {
            String key = poseKey(pt.cell(r, "hive"), pt.cell(r, "hiveState"), (int) pt.longAt(r, "pose"));
            checkHiveState(pt.cell(r, "hive"), pt.cell(r, "hiveState"), POSES);
            poses.put(key, new double[]{pt.doubleAt(r, "dxMm"), pt.doubleAt(r, "dyMm"), pt.doubleAt(r, "headingDeg")});
        }
        CsvTable ct = cameraFile.table;
        if (ct.rowCount() != 1) {
            throw new IllegalArgumentException(CAMERA + ": exactly one row expected, found " + ct.rowCount());
        }
        TagSolve.Mount taped = new TagSolve.Mount(ct.doubleAt(0, "forwardMm"), ct.doubleAt(0, "leftMm"),
                ct.doubleAt(0, "upMm"), ct.doubleAt(0, "pitchDeg"), ct.doubleAt(0, "rollDeg"),
                ct.doubleAt(0, "yawDeg"));
        List<TagSolve.View> views = new ArrayList<TagSolve.View>();
        Set<String> seen = new LinkedHashSet<String>();
        Set<String> missingPoses = new java.util.TreeSet<String>();
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            for (int r = 0; r < t.rowCount(); r++) {
                String id = t.cell(r, "id");
                if (id.isEmpty() || t.cell(r, "camZ").isEmpty()) {
                    continue;
                }
                String hive = t.cell(r, "hive");
                String state = t.cell(r, "hiveState");
                checkHiveState(hive, state, run.name);
                int pose = (int) t.longAt(r, "pose");
                String dedupe = run.name + "/" + poseKey(hive, state, pose) + "/" + t.cell(r, "frameKey") + "/" + id;
                if (!seen.add(dedupe)) {
                    continue;
                }
                double[] p = poses.get(poseKey(hive, state, pose));
                if (p == null) {
                    missingPoses.add(poseKey(hive, state, pose));
                    continue;
                }
                views.add(new TagSolve.View(hive, state, pose, Integer.parseInt(id), p[0], p[1], p[2],
                        t.doubleAt(r, "camX"), t.doubleAt(r, "camY"), t.doubleAt(r, "camZ"),
                        t.doubleAt(r, "camRoll"), t.doubleAt(r, "camPitch"), t.doubleAt(r, "camYaw")));
            }
        }
        for (String k : missingPoses) {
            c.warn("pose %s has frames but no row in %s; its frames are left out", k, POSES);
        }
        c.samples = views.size();
        TagSolve.Result res = TagSolve.solve(views, taped);
        Map<String, Object> out = obj();
        for (String hive : Hive.HIVES) {
            Map<String, Object> h = obj();
            for (String state : Hive.STATES) {
                Map<String, Object> s = obj();
                for (TagSolve.Tag tag : res.tags) {
                    if (tag.hive.equals(hive) && tag.state.equals(state)) {
                        Map<String, Object> o = obj();
                        o.put(Hive.ALONG_MM, FieldLabJson.mm(tag.alongMm()));
                        o.put(Hive.OUT_MM, FieldLabJson.mm(tag.outMm()));
                        o.put(Hive.Z_MM, FieldLabJson.mm(tag.zMm));
                        o.put(Hive.NORMAL_PITCH_DEG, FieldLabJson.ratio(tag.normalPitchDeg));
                        o.put(Hive.VIEWS, FieldLabJson.count(tag.views));
                        o.put(Hive.RESIDUAL_MM, FieldLabJson.mm(tag.residualMm));
                        s.put(Integer.toString(tag.id), o);
                        c.say("%s %s tag %d: along %s, out %s, z %s mm, %d views (%d used), residual %s mm", hive,
                                state, tag.id, fmt(tag.alongMm()), fmt(tag.outMm()), fmt(tag.zMm), tag.views,
                                tag.used, fmt(tag.residualMm));
                    }
                }
                if (!s.isEmpty()) {
                    h.put(state, s);
                }
            }
            if (!h.isEmpty()) {
                out.put(hive, h);
            }
        }
        out.put(Hive.ROW_FIT, rowFit(c, res));
        out.put(Hive.ID_ORDER, idOrder(res));
        CardRun tape = c.extras.get(TAPE);
        if (tape == null) {
            c.warn("no %s: no tape check", TAPE);
        } else {
            put(out, Hive.TAPE_CHECK_MM, tapeCheck(c, res, tape.table));
        }
        Map<String, Object> m = obj();
        m.put(Hive.MOUNT_YAW_DEG, FieldLabJson.ratio(res.mount.yawDeg));
        m.put(Hive.MOUNT_FORWARD_MM, FieldLabJson.mm(res.mount.forwardMm));
        m.put(Hive.MOUNT_LEFT_MM, FieldLabJson.mm(res.mount.leftMm));
        m.put(Hive.MOUNT_UP_MM, FieldLabJson.mm(res.mount.upMm));
        m.put(Hive.MOUNT_PITCH_DEG, FieldLabJson.ratio(res.mount.pitchDeg));
        m.put(Hive.MOUNT_ROLL_DEG, FieldLabJson.ratio(res.mount.rollDeg));
        out.put(Hive.MOUNT, m);
        c.say("mount: yaw %s deg (%s), forward %s mm (%s), left %s mm (%s); up, pitch, roll taped", fmt(res.mount.yawDeg),
                res.yawSolved ? "solved" : "taped, not observable", fmt(res.mount.forwardMm),
                res.forwardSolved ? "solved" : "taped, not observable", fmt(res.mount.leftMm),
                res.leftSolved ? "solved" : "taped, not observable");
        return out;
    }

    private static CardRun need(Context c, String name) {
        CardRun f = c.extras.get(name);
        if (f == null) {
            throw new IllegalArgumentException("FL-10 needs " + name + " in a --runs folder (runbook 5.2)");
        }
        return f;
    }

    static String poseKey(String hive, String state, int pose) {
        return hive + "/" + state + "/" + pose;
    }

    private static void checkHiveState(String hive, String state, String where) {
        if (!Arrays.asList(Hive.HIVES).contains(hive) || !Arrays.asList(Hive.STATES).contains(state)) {
            throw new IllegalArgumentException(where + ": hive '" + hive + "' state '" + state
                    + "' (red or blue; audUp or rearUp)");
        }
    }

    /** The raised CELL in a state: aud in audUp, rear in rearUp. */
    static String raised(String state) {
        return state.equals(Hive.AUD_UP) ? "aud" : "rear";
    }

    private static Map<String, Object> rowFit(Context c, TagSolve.Result res) {
        double[] up = new double[3];
        double[] down = new double[3];
        Map<String, List<TagSolve.Tag>> rows = new TreeMap<String, List<TagSolve.Tag>>();
        for (TagSolve.Tag t : res.tags) {
            double[] acc = t.cell().equals(raised(t.state)) ? up : down;
            acc[0] += t.outMm();
            acc[1] += t.zMm;
            acc[2]++;
            String row = t.hive + "/" + t.state + "/" + t.cell();
            List<TagSolve.Tag> list = rows.get(row);
            if (list == null) {
                list = new ArrayList<TagSolve.Tag>();
                rows.put(row, list);
            }
            list.add(t);
        }
        Map<String, Object> fit = obj();
        if (up[2] > 0) {
            fit.put(Hive.TAG_ROW_UP, pair(up[0] / up[2], up[1] / up[2]));
            c.say("rowFit.tagRowUp: out %s, z %s mm (%d tags)", fmt(up[0] / up[2]), fmt(up[1] / up[2]), (int) up[2]);
        } else {
            c.warn("rowFit.tagRowUp: no tag of a raised CELL was seen");
        }
        if (down[2] > 0) {
            fit.put(Hive.TAG_ROW_DOWN, pair(down[0] / down[2], down[1] / down[2]));
            c.say("rowFit.tagRowDown: out %s, z %s mm (%d tags)", fmt(down[0] / down[2]), fmt(down[1] / down[2]),
                    (int) down[2]);
        } else {
            c.warn("rowFit.tagRowDown: no tag of a lowered CELL was seen; hive.tagRowDown keeps its [MEASURE] "
                    + "default (add poses facing the lowered CELL)");
        }
        double inner = 0;
        double outer = 0;
        double asym = 0;
        int n = 0;
        for (Map.Entry<String, List<TagSolve.Tag>> e : rows.entrySet()) {
            List<TagSolve.Tag> row = e.getValue();
            if (row.size() != 4) {
                c.warn("row %s has %d tags, not 4: left out of offsetAlong", e.getKey(), row.size());
                continue;
            }
            double[] x = new double[4];
            for (int i = 0; i < 4; i++) {
                x[i] = row.get(i).alongMm();
            }
            Arrays.sort(x);
            double center = (x[0] + x[1] + x[2] + x[3]) / 4;
            double li = center - x[1];
            double ri = x[2] - center;
            double lo = center - x[0];
            double ro = x[3] - center;
            inner += (li + ri) / 2;
            outer += (lo + ro) / 2;
            asym = Math.max(asym, Math.max(Math.abs(li - ri), Math.abs(lo - ro)));
            n++;
        }
        if (n > 0) {
            fit.put(Hive.OFFSET_ALONG, pair(inner / n, outer / n));
            c.say("rowFit.offsetAlong: inner %s, outer %s mm (%d rows); asymmetry up to %s mm", fmt(inner / n),
                    fmt(outer / n), n, fmt(asym));
        } else {
            c.warn("rowFit.offsetAlong: no row with 4 tags");
        }
        return fit;
    }

    private static List<Object> pair(double a, double b) {
        List<Object> l = new ArrayList<Object>(2);
        l.add(FieldLabJson.mm(a));
        l.add(FieldLabJson.mm(b));
        return l;
    }

    private static Map<String, Object> idOrder(TagSolve.Result res) {
        Map<String, Object> out = obj();
        for (String hive : Hive.HIVES) {
            for (String cell : new String[]{"aud", "rear"}) {
                Map<Integer, double[]> along = new TreeMap<Integer, double[]>();
                for (TagSolve.Tag t : res.tags) {
                    if (t.hive.equals(hive) && t.cell().equals(cell)) {
                        double[] a = along.get(t.id);
                        if (a == null) {
                            a = new double[2];
                            along.put(t.id, a);
                        }
                        a[0] += t.alongMm();
                        a[1]++;
                    }
                }
                if (along.isEmpty()) {
                    continue;
                }
                List<Map.Entry<Integer, double[]>> list = new ArrayList<Map.Entry<Integer, double[]>>(along.entrySet());
                java.util.Collections.sort(list, (x, y) -> Double.compare(x.getValue()[0] / x.getValue()[1],
                        y.getValue()[0] / y.getValue()[1]));
                List<Object> ids = new ArrayList<Object>();
                for (Map.Entry<Integer, double[]> e : list) {
                    ids.add(BigDecimal.valueOf(e.getKey()));
                }
                out.put(hive + (cell.equals("aud") ? "Aud" : "Rear"), ids);
            }
        }
        return out;
    }

    private static Map<String, Object> tapeCheck(Context c, TagSolve.Result res, CsvTable t) {
        Samples d = new Samples();
        for (int r = 0; r < t.rowCount(); r++) {
            String hive = t.cell(r, "hive");
            String state = t.cell(r, "hiveState");
            int id = (int) t.longAt(r, "id");
            TagSolve.Tag tag = res.tag(hive, state, id);
            if (tag == null) {
                c.warn("tape check: %s %s tag %d was not seen by the camera", hive, state, id);
                continue;
            }
            double dist = Math.sqrt(TagSolve.dist2(new double[]{tag.xMm, tag.yMm, tag.zMm},
                    new double[]{t.doubleAt(r, "dxMm"), t.doubleAt(r, "dyMm"), t.doubleAt(r, "zMm")}));
            d.add(dist);
            c.say("tape check %s %s tag %d: %s mm", hive, state, id, fmt(dist));
            if (dist > TAPE_LIMIT_MM) {
                c.warn("tape check: %s %s tag %d is %s mm from its tape (over %s mm): check the camera axis "
                        + "convention [VERIFY], the mount, and the poses", hive, state, id, fmt(dist),
                        fmt(TAPE_LIMIT_MM));
            }
        }
        return dist(c, Hive.TAPE_CHECK_MM, d, FieldLabKeys.MM_BIN, FieldLabKeys.MM_BINS);
    }
}
