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
    private int countOff;
    private int countUnknown;
    private int countOver;
    private int typesWrong;
    private int typesTotal;
    private int stagedMissed;
    private int staged;

    /** The held count, its types, and "a ball is at the gate", against the balls in the path. */
    private void ballCount(BallWorld w, org.firstinspires.ftc.teamcode.superstructure.SuperState s) {
        int n = w.path().count();
        countUnknown += s.countKnown ? 0 : 1;
        countOff += !s.countKnown || s.heldCount != n ? 1 : 0;
        countOver += s.countKnown && s.heldCount > n ? 1 : 0;
        for (int i = 0; i < Math.min(n, s.queue.size()); i++) {
            typesTotal++;
            typesWrong += s.queue.type(i).isNectar() != (w.path().ball(i).piece == Ball.NECTAR) ? 1 : 0;
        }
        if (n > 0 && Math.abs(w.path().ball(0).s - org.firstinspires.ftc.teamcode.sim.ball.IndexerPath.p1(w.path().ball(0).radius())) < 1e-3) {
            staged++;
            stagedMissed += s.ballStaged ? 0 : 1;
        }
    }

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
        ballCount(r.world.balls, s.sup);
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
        trust(r, t);
        hives(r, t);
        if (w.frameAgeS() < lastAge || Double.isNaN(lastAge)) {
            frames++;
        }
        lastAge = w.frameAgeS();
        tooMany(r.world.balls(), w, r.world, r.robot.state());
        look(r.world.balls(), r.world, Double.isNaN(lastS) ? 0 : t - lastS);
        if (t >= nextBallS) {
            nextBallS = t + 0.5;
            balls(r.world.balls(), w, r.world);
        }
        lastS = t;
    }

    private final TreeMap<String, Integer> trust = new TreeMap<>();
    private double nextTrustS;

    /** Trust, and every 5 s the sigmas the shot gate judges. */
    private void trust(MatchRunner r, double t) {
        org.firstinspires.ftc.teamcode.localization.PoseState p = r.robot.state().loc;
        trust.merge(String.valueOf(p.trust), 1, Integer::sum);
        if (Boolean.getBoolean("sigmas") && t >= nextTrustS) {
            nextTrustS = t + 5.0;
            System.out.printf("  SIGMA t %.0f x %.0f y %.0f mm heading %.2f deg suspect %b %s src %s pos %.0f anchor %.0f s walls %.0f %.0f %.0f%n", t, 1e3 * Math.sqrt(p.pXX),
                    1e3 * Math.sqrt(p.pYY), Math.toDegrees(Math.sqrt(p.pHH)), p.headingSuspect, p.trust, p.headingSource, 1e3 * p.positionSigmaM(),
                    p.anchorAgeS, p.wallFixAgeS[0], p.wallFixAgeS[1], p.wallFixAgeS[2]);
        }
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

    /** Why a loose ball is not remembered: what the webcam had of it since it came to rest. */
    private static final String[] WHY = {"rolling", "never in view", "seen only past 2.3 m", "in view under 0.25 s", "in view only in fast turns",
        "in view, never tracked", "forgotten", "in view now, lost"};
    /** False tracks: assumed in the LOADING ZONE, in the GARDEN, seen with a ball within 0.5 m, or with none. */
    private final int[] falseBy = new int[4];
    private long ballTruthOurs;
    private long ballFoundOurs;
    private final int[] why = new int[WHY.length];
    private final double[] viewed = new double[256];
    private final double[] steady = new double[256];
    private final double[] viewedNear = new double[256];
    private final boolean[] known = new boolean[256];
    private final double[] atX = new double[256];
    private final double[] atY = new double[256];
    private final org.firstinspires.ftc.teamcode.perception.CameraModel cam =
            org.firstinspires.ftc.teamcode.perception.CameraModel.fromConfig();
    private final double[] px = new double[2];

    private int tooMany;

    /** One line per G407: what the robot believed when a fifth ball came in. */
    private void tooMany(BallWorld bw, WorldView w, SimWorld world, org.firstinspires.ftc.teamcode.RobotState s) {
        int now = bw.referee().fouls(org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.G407);
        if (now > tooMany) {
            int known = 0;
            int there = 0;
            double c = Math.cos(world.chassis.headingRad);
            double sn = Math.sin(world.chassis.headingRad);
            double mx = world.chassis.xM + 0.35 * c;
            double my = world.chassis.yM + 0.35 * sn;
            for (int i = 0; i < w.ballCount(); i++) {
                known += Math.hypot(w.ballXM(i) - mx, w.ballYM(i) - my) < 0.4 && w.ballConf(i) >= 0.3 ? 1 : 0;
            }
            for (int i = 0; i < bw.size(); i++) {
                there += bw.ball(i).where == Ball.Where.FLOOR && Math.hypot(bw.ball(i).x - mx, bw.ball(i).y - my) < 0.4 ? 1 : 0;
            }
            System.out.printf("G407AT %.1f robot %.2f %.2f %.0f true %d believed held %d limit %d index %s shovel %s, balls by the mouth: %d, known %d%n",
                    world.nowNs() * 1e-9, world.chassis.xM, world.chassis.yM, Math.toDegrees(world.chassis.headingRad), bw.controlled(),
                    s.sup.heldCount, s.sup.limitCount(), s.sup.index, s.sup.shovel, there, known);
        }
        tooMany = now;
    }

    private void look(BallWorld bw, SimWorld world, double dt) {
        double c = Math.cos(world.chassis.headingRad);
        double s = Math.sin(world.chassis.headingRad);
        for (int i = 0; i < bw.size(); i++) {
            Ball b = bw.ball(i);
            if (b.where != Ball.Where.FLOOR || Math.hypot(b.x - atX[i], b.y - atY[i]) > 0.10) {
                viewed[i] = 0;
                steady[i] = 0;
                viewedNear[i] = 0;
                known[i] = false;
                atX[i] = b.x;
                atY[i] = b.y;
            }
            if (b.where == Ball.Where.FLOOR && inView(b, world, c, s)) {
                viewed[i] += dt;
                steady[i] += Math.abs(world.chassis.omegaRadPerS) < Math.toRadians(120) ? dt : 0;
                viewedNear[i] += Math.hypot(b.x - world.chassis.xM, b.y - world.chassis.yM) < 2.5 ? dt : 0;
            }
        }
    }

    private boolean inView(Ball b, SimWorld world, double c, double s) {
        return cam.floorToPixelCs(b.x, b.y, b.radius(), world.chassis.xM, world.chassis.yM, c, s, px)
                && org.firstinspires.ftc.teamcode.perception.CameraModel.inImage(px[0], px[1], 2.0)
                && Math.hypot(b.x - world.chassis.xM, b.y - world.chassis.yM) < 3.6;
    }

    private void miss(int i, Ball b, SimWorld world) {
        double c = Math.cos(world.chassis.headingRad);
        double s = Math.sin(world.chassis.headingRad);
        why[Math.hypot(b.vx, b.vy) > 0.15 ? 0 : viewed[i] <= 0 ? 1 : known[i] ? inView(b, world, c, s) ? 7 : 6
                : viewedNear[i] <= 0 ? 2 : viewed[i] < 0.25 ? 3 : steady[i] < 0.25 ? 4 : 5]++;
        if (viewed[i] > 1 && steady[i] > 0.25 && !known[i] && Boolean.getBoolean("trackTrace")) {
            System.out.printf("UNTRACKED %.1f ball %.2f %.2f robot %.2f %.2f near %.2f%n", world.nowNs() * 1e-9, b.x, b.y,
                    world.chassis.xM, world.chassis.yM, viewedNear[i]);
        }
    }

    private void balls(BallWorld bw, WorldView w, SimWorld world) {
        boolean[] used = new boolean[w.ballCount()];
        for (int i = 0; i < bw.size(); i++) {
            Ball b = bw.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            boolean ours = b.piece == Ball.POLLEN || b.color == Alliance.RED; // what the robot may pick up
            ballTruth++;
            ballTruthOurs += ours ? 1 : 0;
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
                ballFoundOurs += ours ? 1 : 0;
                known[i] = true;
            } else if (ours) {
                miss(i, b, world);
            }
        }
        for (int j = 0; j < used.length; j++) {
            tracks += w.ballConf(j) >= 0.3 ? 1 : 0;
            if (w.ballConf(j) >= 0.3 && !used[j]) {
                tracksFalse++;
                int src = w.ballSource(j);
                boolean near = false;
                for (int i = 0; i < bw.size(); i++) {
                    Ball b = bw.ball(i);
                    near |= b.where == Ball.Where.FLOOR && Math.hypot(w.ballXM(j) - b.x, w.ballYM(j) - b.y) < 0.5;
                }
                falseBy[src == WorldView.SOURCE_PRIOR_LOADING_ZONE ? 0 : src == WorldView.SOURCE_PRIOR_GARDEN ? 1
                        : near ? 2 : 3]++;
            }
        }
    }

    /** One report; {@code name} says which part of the match. */
    public void print(String name) {
        double[] p = Arrays.copyOf(posErr, n);
        double[] h = Arrays.copyOf(headErr, n);
        System.out.printf("SENSE %s red HIVE tag fixes used while it moved %d, loops with error over 3 sigma %.1f%%%n", name, movingTags, 100.0 * overclaim / n);
        Arrays.sort(p);
        Arrays.sort(h);
        System.out.println("SENSE " + name + " trust " + trust);
        System.out.printf("SENSE %s pose mm median %.0f p95 %.0f max %.0f | heading deg median %.2f p95 %.2f%n", name,
                1e3 * p[n / 2], 1e3 * p[(int) (0.95 * n)], 1e3 * p[n - 1], Math.toDegrees(h[n / 2]),
                Math.toDegrees(h[(int) (0.95 * n)]));
        System.out.printf("SENSE %s TIPs %d missed %d open %s, delay mean %.2f worst %.2f [%s], wrong up-CELL %.1f s, TIPs counted by tags %d%n",
                name, tipsTrue, tipsMissed, !Double.isNaN(flipS[0]), tipSumS / Math.max(1, tipsTrue - tipsMissed),
                tipWorstS, tipLog.toString().trim(), wrongUpS, falseTips);
        System.out.printf("SENSE %s balls found %.0f%% of %d, false tracks %.0f%% of %d, webcam frames %d%n", name,
                100.0 * ballFound / Math.max(1, ballTruth), ballTruth, 100.0 * tracksFalse / Math.max(1, tracks), tracks,
                frames);
        StringBuilder sb = new StringBuilder("SENSE " + name + " balls missed, share of those we may take:");
        for (int i = 0; i < WHY.length; i++) {
            sb.append(String.format(" %s %.1f%%,", WHY[i], 100.0 * why[i] / Math.max(1, ballTruthOurs)));
        }
        System.out.printf("SENSE %s our balls found %.1f%% of %d; false tracks: LOADING ZONE guess %d, GARDEN guess %d, near a ball %d, "
                + "no ball %d%n", name, 100.0 * ballFoundOurs / Math.max(1, ballTruthOurs), ballTruthOurs, falseBy[0], falseBy[1],
                falseBy[2], falseBy[3]);
        System.out.println(sb);
        System.out.printf("SENSE %s ball count unknown %.1f%% of loops%n", name, 100.0 * countUnknown / Math.max(1, this.n));
        System.out.printf("SENSE %s ball count wrong %.1f%% of loops (too high %.1f%%), types wrong %.1f%%, staged ball not seen %.1f%% of %d%n",
                name, 100.0 * countOff / Math.max(1, this.n), 100.0 * countOver / Math.max(1, this.n),
                100.0 * typesWrong / Math.max(1, typesTotal), 100.0 * stagedMissed / Math.max(1, staged), staged);
        System.out.println("SENSE " + name + " tags " + tag);
        System.out.println("SENSE " + name + " walls " + wall);
    }
}
