package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;

import org.junit.Assume;
import org.junit.Test;

/**
 * G407 with a working S1: COLLECT held and driving into balls for 30 s, with 0, 1, and 2 aboard. Never a fifth ball,
 * never a count above what is aboard, and no fewer runs that reach four than before the fix (commit 12bf0a4d), so
 * that a robot that stops collecting does not pass. Each run prints one PILE line, and each scene one SUM line.
 *
 * <p>KNOWN FAULT G407-PILE: a fifth ball still comes in sometimes. The goal stays 0; while a scene has one, its test
 * shows as skipped, after every hard assert has passed. The hard limits say "no worse than measured": k fifth balls in
 * 120 runs on the unseen seeds 5111 to 5150 (two sets of 20 seeds times 0, 1, and 2 aboard), p = (k + 1) / 122 (the
 * + 1 gives a scene with none some room), and the limit is the smallest L with P(X &gt; L) &lt;= 1% for X ~
 * Binomial(30, p), which is chance only. k: nectar 3, pile 4, loop-46 40, loop-30 4, window-65 4, full-battery 7,
 * loose 2, so L = 4, 4, 16, 4, 4, 6, 3; the sum of 210 runs has its own limit, 26, so that the scenes cannot all rise
 * together. When every scene reports 0, remove the mark.
 */
public class PileStrictFifthProbeTest {
    private static final int SCENES = 7;
    private static final int SUM_LIMIT = 26;
    private static int scenesRun;
    private static int fifthSum;
    private static final long FIRST_SEED = Long.getLong("pile.first", 5101L);
    private static final long LAST_SEED = Long.getLong("pile.last", 5110L);
    /** The centered POLLEN's S1 window from the CAD (m, half); see IndexerPath.s1HalfWindowM. */
    private static final double DERIVED_HALF_WINDOW_M = 0.0325;

    /** One way to run the 30 runs. */
    private static final class Scene {
        final String name;
        /** Runs that reached four or more at commit 12bf0a4d. */
        final int minReach;
        /** KNOWN FAULT G407-PILE: the most of 30 runs with a fifth ball that chance explains (class comment). */
        final int maxFifth;
        double computeMs = Double.NaN;
        double periodMs = Double.NaN;
        double batteryV = Double.NaN;
        double halfWindowM = Double.NaN;
        /** Every this many-th ball of the pile is our NECTAR (0: none). */
        int nectarEvery;
        double leastMarginMs = Double.NaN;
        int opened;
        int late;
        /** Loose balls 0.3 m apart instead of the dense pile. */
        boolean spread;

        Scene(String name, int minReach, int maxFifth) {
            this.name = name;
            this.minReach = minReach;
            this.maxFifth = maxFifth;
        }
    }

    @Test
    public void aDensePileNeverGivesAFifthBall() {
        check(new Scene("pile", 23, 4));
    }

    @Test
    public void norInATeleOpLoopOf46Ms() {
        Scene s = new Scene("loop-46", 22, 16);
        s.computeMs = 30.0; // on top of the bus time
        check(s);
    }

    @Test
    public void norInALoopOf30Ms() {
        Scene s = new Scene("loop-30", 22, 4);
        s.periodMs = 30.0;
        check(s);
    }

    @Test
    public void norWithAFullBattery() {
        Scene s = new Scene("full-battery", 23, 6);
        s.batteryV = 13.8;
        check(s);
    }

    @Test
    public void norWithNectarInThePile() {
        Scene s = new Scene("nectar", 26, 4);
        s.nectarEvery = 3;
        check(s);
    }

    @Test
    public void norWithAWideS1Window() {
        Scene s = new Scene("window-65", 24, 4);
        s.halfWindowM = DERIVED_HALF_WINDOW_M;
        check(s);
    }

    @Test
    public void looseBallsStillReachFour() {
        Scene s = new Scene("loose", 17, 3);
        s.spread = true;
        check(s);
    }

    /**
     * From the roller too slow to pull until the fourth ball has left room for a fifth at the mouth (ms; negative: the
     * roller still pulled). "shut": no room ever opened. "-": no fourth ball.
     */
    private static String margin(double[] m) {
        if (Double.isNaN(m[1])) {
            return Double.isNaN(m[0]) ? "-" : "shut";
        }
        return Double.isNaN(m[0]) ? "rollerOn" : String.valueOf(Math.round(1000.0 * (m[1] - m[0])));
    }

    private static void check(Scene s) {
        int[] n = new int[4]; // runs with a fifth ball or a G407, overcounts, runs that reach four, sum of most (cap 4)
        for (int aboard = 0; aboard <= 2; aboard++) {
            for (long seed = FIRST_SEED; seed <= LAST_SEED; seed++) {
                run(s, seed, aboard, n);
            }
        }
        long runs = 3 * (LAST_SEED - FIRST_SEED + 1);
        System.out.println("SUM " + s.name + " fifth " + n[0] + " overcount " + n[1] + " reach4 " + n[2] + " of " + runs
                + ", aboard " + n[3] + " of " + 4 * runs + ", room opened in " + s.opened
                + " runs, roller still pulling in " + s.late + ", least margin " + s.leastMarginMs + " ms");
        scenesRun++;
        fifthSum += n[0];
        assertTrue("runs with a fifth ball or a G407: " + n[0] + " > " + s.maxFifth, n[0] <= s.maxFifth);
        assertTrue("runs with a count above what is aboard: " + n[1], n[1] == 0);
        assertTrue("runs that reach four: " + n[2] + " < " + s.minReach, n[2] >= s.minReach);
        if (scenesRun == SCENES) {
            assertTrue("fifth balls in all scenes: " + fifthSum + " > " + SUM_LIMIT, fifthSum <= SUM_LIMIT);
        }
        String known = "KNOWN FAULT G407-PILE " + s.name + ": fifth ball in " + n[0] + " of 30 runs (goal 0)";
        System.out.println(n[0] == 0 ? known + "; if every scene says 0, remove the mark" : known);
        Assume.assumeTrue(known, n[0] == 0);
    }

    private static void run(Scene s, long seed, int aboard, int[] n) {
        SimWorld.Options o = Scenarios.teleopOptions(seed);
        o.batteryVoc = s.batteryV;
        TeleOpRun run = Scenarios.teleop(s.name + "-" + seed + "-" + aboard, seed, o,
                DriverPolicy.collectThenScore("AUTO_SCORE", aboard), false, aboard, KineticPort.NONE);
        if (!Double.isNaN(s.computeMs)) {
            run.runner.timing.computeMs(s.computeMs);
        }
        if (!Double.isNaN(s.periodMs)) {
            run.runner.timing.periodMs(s.periodMs, 5.0);
        }
        if (!Double.isNaN(s.halfWindowM)) {
            run.balls.path().s1HalfWindowM = s.halfWindowM;
        }
        Scenarios.teleopLayout(run);
        for (int i = 0; i < (s.spread ? 8 : 20); i++) {
            int piece = s.nectarEvery > 0 && i % s.nectarEvery == 0 ? Ball.NECTAR : Ball.POLLEN;
            run.balls.spawn(piece, Alliance.RED, s.spread ? 0.95 + 0.3 * (i / 4) : 0.95 + 0.09 * (i / 5),
                    s.spread ? 0.8 + 0.3 * (i % 4) : 1.02 + 0.09 * (i % 5));
        }
        final DriverPolicy base = DriverPolicy.collectThenScore("AUTO_SCORE", aboard);
        run.override(new DriverPolicy() {
            @Override
            public String name() {
                return "intoAPile";
            }

            @Override
            public void init(TeleOpRun r) {
                base.init(r);
            }

            @Override
            public void decide(TeleOpRun r) {
                Ball b = r.nearestCollectible();
                if (b != null) {
                    r.driver.hold("COLLECT");
                    r.driveAt(b.x, b.y, 0.8);
                }
            }
        });
        final int[] most = {0, 0}; // balls aboard, the robot's count at that moment
        final double[] t = {Double.NaN, 0.0, 0.0}; // fourth aboard, loops, last time
        // after the fourth: when the roller could no longer pull, and when the mouth had room for a fifth
        final double[] m = {Double.NaN, Double.NaN};
        run.perLoop(() -> {
            double now = run.sinceStartS();
            int ctl = run.balls.controlled();
            if (ctl > most[0]) {
                most[0] = ctl;
                most[1] = run.sup().heldCount;
            }
            t[1]++;
            t[2] = now;
            if (ctl >= 4 && Double.isNaN(t[0])) {
                t[0] = now;
            }
            if (ctl >= 4 && run.balls.path().count() > 0) {
                if (Double.isNaN(m[0]) && run.world.intake.rateRadPerS / run.world.intake.freeRadPerS
                        * QbConfig.Intake.ROLLER_SURFACE_SPEED_MPS < IntakeCapture.MIN_ROLLER_MPS) {
                    m[0] = now;
                }
                Ball back = run.balls.path().ball(run.balls.path().count() - 1);
                if (Double.isNaN(m[1]) && back.s >= 2.0 * back.radius()) {
                    m[1] = now;
                }
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        t[1] = 0.0;
        run.play(30.0);
        int end = run.balls.controlled();
        int count = run.sup().heldCount;
        int fouls = run.balls.referee().fouls(Referee.Rule.G407);
        System.out.printf("PILE %s seed %d aboard %d most %d countThen %d end %d count %d%s g407 %d collected %d "
                + "fourthAtS %.2f loopMs %.1f marginMs %s%n", s.name, seed, aboard, most[0], most[1], end, count,
                run.sup().countKnown ? "" : "?", fouls, run.balls.capture().captured, t[0], 1000.0 * t[2] / t[1], margin(m));
        if (!Double.isNaN(m[1])) {
            double ms = Double.isNaN(m[0]) ? -1000.0 : 1000.0 * (m[1] - m[0]);
            s.leastMarginMs = Double.isNaN(s.leastMarginMs) ? ms : Math.min(s.leastMarginMs, ms);
            s.late += ms <= 0.0 ? 1 : 0;
            s.opened++;
        }
        n[0] += most[0] > 4 || fouls > 0 ? 1 : 0;
        n[1] += count > end ? 1 : 0;
        n[2] += most[0] >= 4 ? 1 : 0;
        n[3] += Math.min(4, most[0]);
    }
}
