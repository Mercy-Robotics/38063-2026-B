package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.firstinspires.ftc.teamcode.localization.UpdateRecord;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.world.WorldView;

import java.util.Arrays;
import java.util.TreeMap;

/** What the robot's sensors told it, against the truth: pose error, updates used and refused, TIPs, and loose balls. */
public final class SenseMeter {
    private static final double MATCH_M = 0.25;
    private static final String[] FACE = {"front", "left", "right", "rear"};

    private double[] posErr = new double[1 << 14];
    private double[] headErr = new double[1 << 14];
    private int n;
    private final TreeMap<String, Integer> tag = new TreeMap<>();
    private final TreeMap<String, Integer> wall = new TreeMap<>();
    private final boolean[] truthUp = new boolean[2];
    private final double[] flipS = {Double.NaN, Double.NaN};
    private final StringBuilder tipLog = new StringBuilder();
    private int tipsTrue;
    private int tipsMissed;
    private double tipWorstS;
    private double tipSumS;
    private double wrongUpS;
    private long falseTips;
    private double lastS = Double.NaN;
    private double nextBallS;
    private long ballTruth;
    private long ballFound;
    private long tracks;
    private long tracksFalse;
    private long frames;
    private double lastAge = Double.NaN;
    private boolean started;
    private int movingTags;
    /** Bits of the red HIVE's tags. */
    private static final int RED_TAGS = 0xFF;
    private int overclaim;
    private double nextLogS;

    /** After every loop while the match runs. */
    public void tick(MatchRunner r, WorldView w) {
        double t = r.world.nowS();
        RobotState s = r.robot.state();
        QbLocalizer q = r.robot.localization().localizer();
        if (n == posErr.length) {
            posErr = Arrays.copyOf(posErr, 2 * n);
            headErr = Arrays.copyOf(headErr, 2 * n);
        }
        posErr[n] = Math.hypot(s.xM - r.world.chassis.xM, s.yM - r.world.chassis.yM);
        headErr[n++] = Math.abs(Math.IEEEremainder(s.headingRad - r.world.chassis.headingRad, 2 * Math.PI));
        count(tag, "", q.record(QbLocalizer.REC_TAG), RejectReason.DUPLICATE);
        for (int f = 0; f < 4; f++) {
            count(wall, FACE[f] + " ", q.record(QbLocalizer.REC_WALL + f), null);
        }
        boolean moving = r.world.hives().movingAt(0, r.world.nowNs());
        movingTags += moving && q.record(QbLocalizer.REC_TAG).accepted && (q.tagOut().tagMask & RED_TAGS) != 0 ? 1 : 0;
        double sig = s.loc.positionSigmaM();
        overclaim += posErr[n - 1] > 3.0 * sig ? 1 : 0;
        if (Boolean.getBoolean("senseLog") && posErr[n - 1] > 0.03 && t > nextLogS) {
            nextLogS = t + 0.1;
            System.out.printf("  ERR t %.2f err %.0f mm sigma %.0f moving %b midTip %b tag %s %b%n", t, 1e3 * posErr[n - 1], 1e3 * sig,
                    moving, r.robot.localization().hives().midTip(0, r.world.nowNs()), q.record(QbLocalizer.REC_TAG).reason,
                    q.record(QbLocalizer.REC_TAG).accepted);
        }
        hives(r, t);
        if (w.frameAgeS() < lastAge || Double.isNaN(lastAge)) {
            frames++;
        }
        lastAge = w.frameAgeS();
        if (t >= nextBallS) {
            nextBallS = t + 0.5;
            balls(r.world.balls(), w);
        }
        lastS = t;
    }

    private static void count(TreeMap<String, Integer> m, String p, UpdateRecord rec, RejectReason skip) {
        if (rec.accepted) {
            m.merge(p + "USED", 1, Integer::sum);
        } else if (rec.reason != RejectReason.NONE && rec.reason != skip) {
            m.merge(p + rec.reason, 1, Integer::sum);
        }
    }

    private void hives(MatchRunner r, double t) {
        HiveModel m = r.robot.localization().hives();
        for (int h = 0; h < 2; h++) {
            boolean up = r.world.hives().audUpAt(h, r.world.nowNs());
            if (started && up != truthUp[h]) {
                if (!Double.isNaN(flipS[h]) && h == 0) {
                    tipsMissed++;
                }
                flipS[h] = t;
                tipsTrue += h == 0 ? 1 : 0;
            }
            truthUp[h] = up;
            if (h == 0) {
                boolean wrong = m.audUp(0) != up || m.confidence(0) <= HiveModel.UNKNOWN;
                if (wrong && !Double.isNaN(lastS)) {
                    wrongUpS += t - lastS;
                }
                if (!wrong && !Double.isNaN(flipS[0])) {
                    double d = t - flipS[0];
                    tipSumS += d;
                    tipWorstS = Math.max(tipWorstS, d);
                    tipLog.append(String.format("%.2f ", d));
                    flipS[0] = Double.NaN;
                }
            }
        }
        falseTips = m.tips(0);
        started = true;
    }

    private void balls(BallWorld bw, WorldView w) {
        boolean[] used = new boolean[w.ballCount()];
        for (int i = 0; i < bw.size(); i++) {
            Ball b = bw.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            ballTruth++;
            BallKind k = b.piece == Ball.POLLEN ? BallKind.POLLEN
                    : b.color == Alliance.RED ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE;
            int best = -1;
            double d = MATCH_M;
            for (int j = 0; j < used.length; j++) {
                double e = Math.hypot(w.ballXM(j) - b.x, w.ballYM(j) - b.y);
                if (!used[j] && w.ballConf(j) >= 0.3 && w.ballKind(j) == k && e < d) {
                    d = e;
                    best = j;
                }
            }
            if (best >= 0) {
                used[best] = true;
                ballFound++;
            }
        }
        for (int j = 0; j < used.length; j++) {
            tracks += w.ballConf(j) >= 0.3 ? 1 : 0;
            tracksFalse += w.ballConf(j) >= 0.3 && !used[j] ? 1 : 0;
        }
    }

    /** One report; {@code name} says which part of the match. */
    public void print(String name) {
        double[] p = Arrays.copyOf(posErr, n);
        double[] h = Arrays.copyOf(headErr, n);
        System.out.printf("SENSE %s red HIVE tag fixes used while it moved %d, loops with error over 3 sigma %.1f%%%n", name, movingTags, 100.0 * overclaim / n);
        Arrays.sort(p);
        Arrays.sort(h);
        System.out.printf("SENSE %s pose mm median %.0f p95 %.0f max %.0f | heading deg median %.2f p95 %.2f%n", name,
                1e3 * p[n / 2], 1e3 * p[(int) (0.95 * n)], 1e3 * p[n - 1], Math.toDegrees(h[n / 2]),
                Math.toDegrees(h[(int) (0.95 * n)]));
        System.out.printf("SENSE %s TIPs %d missed %d open %s, delay mean %.2f worst %.2f [%s], wrong up-CELL %.1f s, TIPs counted by tags %d%n",
                name, tipsTrue, tipsMissed, !Double.isNaN(flipS[0]), tipSumS / Math.max(1, tipsTrue - tipsMissed),
                tipWorstS, tipLog.toString().trim(), wrongUpS, falseTips);
        System.out.printf("SENSE %s balls found %.0f%% of %d, false tracks %.0f%% of %d, webcam frames %d%n", name,
                100.0 * ballFound / Math.max(1, ballTruth), ballTruth, 100.0 * tracksFalse / Math.max(1, tracks), tracks,
                frames);
        System.out.println("SENSE " + name + " tags " + tag);
        System.out.println("SENSE " + name + " walls " + wall);
    }
}
