package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.FlowerDrain;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture;
import org.firstinspires.ftc.teamcode.sim.shot.CellContact;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;

/**
 * What the sim driver wants, loop by loop (M5-PLAN.md 8 SIM; TEST-PLAN.md 6.6): a policy looks at the field through
 * {@link TeleOpRun} (the truth a driver sees) and asks {@link SimDriver} for presses and stick pushes. It never writes
 * robot state. The four named policies of the plan:
 * <ul>
 * <li>{@link #collectThenScore}: drive at the nearest ball we may take with COLLECT held; at {@code scoreAt} aboard (or
 * nothing left nearby) hold the score job (AUTO_SCORE: RT score spot; AIM_ASSIST: RT fire) with the sticks let go,
 * until the robot is empty;</li>
 * <li>{@link #flowerFirst}: first a FLOWER pull (drive to the nearest FLOWER with POLLEN, face it, hold LT; tried even
 * with a ball aboard, so the refusal is the robot's), then
 * {@link #collectThenScore};</li>
 * <li>{@link #parkAt}: a wrapper: from {@code leftS} seconds left (0:20 by default), let go of everything and hold the
 * park job;</li>
 * <li>{@link #manualPresets}: MANUAL (picked in INIT): collect, drive to the preset spot (39 in out from our up CELL, back
 * to the CELL, the turret at 0 deg looks out the back), stop, hold RT (fire preset) until empty.</li>
 * </ul>
 * Every policy taps the drive-frame job once after START: the sim driver steers robot-centric (it reads the truth pose,
 * not a field frame). Every INIT runs {@link Init}: alliance, mode, the count entry, and the hands-off INIT confirm.
 * Times and distances here are a driver's habits [est].
 */
public interface DriverPolicy {
    String name();

    /** One INIT loop (default: {@link Init} with no mode change and no balls). */
    void init(TeleOpRun run);

    /** One PLAY loop. */
    void decide(TeleOpRun run);

    /** The StarterBot preset spot's range from the CELL (39 in, the {@code PRESET_RESET} text) [est]. */
    double PRESET_RANGE_M = 39.0 * 0.0254;

    // ---------------------------------------------------------------- factories

    static DriverPolicy collectThenScore(String mode, int preload) {
        return new CollectThenScore("collectThenScore", mode, new Init(mode, preload), 4);
    }

    static DriverPolicy flowerFirst(int preload) {
        return new FlowerFirst(new Init("AUTO_SCORE", preload));
    }

    /** {@link #flowerFirst} with no ball count entered in INIT (the pockets are not known empty). */
    static DriverPolicy flowerFirstNoCount(int preload) {
        return new FlowerFirst(new Init("AUTO_SCORE", preload).noCountEntry());
    }

    static DriverPolicy parkAt(DriverPolicy base, double leftS) {
        return new ParkAt(base, leftS);
    }

    static DriverPolicy manualPresets(int preload) {
        return new ManualPresets(new Init("MANUAL", preload));
    }

    /**
     * From {@code leftS} seconds left the driver keeps pushing the sticks hard (and holds COLLECT), whatever the robot
     * does: the forced park must ignore it (TEST-PLAN.md 4.15).
     */
    static DriverPolicy keepPushing(DriverPolicy base, double leftS) {
        return new KeepPushing(base, leftS, null);
    }

    /** As {@link #keepPushing}, and from {@code liftLeftS} seconds left also holds the MANUAL lift-up job. */
    static DriverPolicy liftUpThenPush(DriverPolicy base, double liftLeftS, double pushLeftS) {
        return new KeepPushing(base, pushLeftS, new double[]{liftLeftS});
    }

    /**
     * An empty robot that waits, then at {@code leftS} seconds left drives to the nearest FLOWER with POLLEN and holds the
     * FLOWER pull to the end (the pull is still draining when the forced park takes over) [est timing].
     */
    static DriverPolicy latePull(double leftS) {
        return new LatePull(new Init("AUTO_SCORE", 0), leftS);
    }

    /** INIT jobs only, then nothing (fault scenarios script the rest). */
    static DriverPolicy idle(String mode, int preload) {
        return new Scripted("idle", new Init(mode, preload));
    }

    // ---------------------------------------------------------------- INIT

    /**
     * The INIT routine (PORT-MAP.md 6.3), by time since INIT began: 0.2 s alliance RED; 0.6 s the mode hold (not for
     * AUTO_SCORE, the default); 2.0 s the ball count, one press per ball (0.3 s apart; for 0 balls up then down, so the
     * count is entered, not UNKNOWN); 4.0 s the INIT confirm held 1 s, hands off, the turret on its ZERO stop.
     */
    final class Init {
        final String mode;
        final int balls;
        boolean noCount;
        private int step;

        Init(String mode, int balls) {
            this.mode = mode;
            this.balls = balls;
        }

        /** No count entry: the count stays UNKNOWN (the refusal cases). */
        Init noCountEntry() {
            noCount = true;
            return this;
        }

        void run(TeleOpRun run) {
            SimDriver d = run.driver;
            double t = run.sinceInitS();
            d.mode(mode);
            d.sticks(0.0, 0.0, 0.0);
            if (step == 0 && t >= 0.2) {
                d.press("ALLIANCE_RED");
                step = 1;
            }
            if (step == 1 && t >= 0.6) {
                if (!"AUTO_SCORE".equals(mode)) {
                    d.holdTimed("MANUAL".equals(mode) ? "MODE_MANUAL" : "MODE_AIM_ASSIST");
                }
                step = 2;
            }
            int presses = balls == 0 ? 2 : balls;
            if (!noCount && step >= 2 && step < 2 + presses && t >= 2.0 + 0.3 * (step - 2)) {
                d.press(balls == 0 && step == 3 ? "COUNT_DOWN" : "COUNT_UP");
                step++;
            } else if (noCount && step == 2) {
                step = 2 + presses;
            }
            if (step == 2 + presses && t >= 4.0) {
                d.holdTimed("INIT_CONFIRM");
                step++;
            }
        }
    }

    // ---------------------------------------------------------------- policies

    /** INIT only; PLAY does nothing (the test scripts the driver itself). */
    final class Scripted implements DriverPolicy {
        private final String name;
        private final Init init;

        Scripted(String name, Init init) {
            this.name = name;
            this.init = init;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public void init(TeleOpRun run) {
            init.run(run);
        }

        @Override
        public void decide(TeleOpRun run) {
        }
    }

    /** See the interface comment. */
    class CollectThenScore implements DriverPolicy {
        enum S { START, COLLECT, SCORE }

        private final String name;
        final String mode;
        final Init init;
        final int scoreAt;
        S s = S.START;
        long enteredNs;
        long emptySinceNs = Long.MIN_VALUE;
        /** Scoring rounds and collect rounds started (reports). */
        public int scoreRounds;

        CollectThenScore(String name, String mode, Init init, int scoreAt) {
            this.name = name;
            this.mode = mode;
            this.init = init;
            this.scoreAt = scoreAt;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public void init(TeleOpRun run) {
            init.run(run);
        }

        void to(TeleOpRun run, S next) {
            s = next;
            enteredNs = run.nowNs();
            emptySinceNs = Long.MIN_VALUE;
            run.driver.releaseAll();
        }

        double inStateS(TeleOpRun run) {
            return (run.nowNs() - enteredNs) * 1e-9;
        }

        /** The score job of this mode. */
        String scoreJob() {
            return "AIM_ASSIST".equals(mode) ? "FIRE" : "SCORE_ASSIST";
        }

        @Override
        public void decide(TeleOpRun run) {
            SimDriver d = run.driver;
            d.mode(mode);
            switch (s) {
                case START:
                    to(run, S.COLLECT);
                    d.press("DRIVE_FRAME");                // robot-centric (see the interface comment)
                    break;
                case COLLECT:
                    collect(run);
                    break;
                default:
                    score(run);
                    break;
            }
        }

        void collect(TeleOpRun run) {
            SimDriver d = run.driver;
            int held = run.held();
            Ball b = run.nearestCollectible();
            if (held >= scoreAt || held > 0 && (b == null || inStateS(run) > 25.0)) {
                to(run, S.SCORE);
                scoreRounds++;
                return;
            }
            if (b == null) {
                d.release("COLLECT");
                d.sticks(0.0, 0.0, 0.0);
                return;
            }
            d.hold("COLLECT");
            run.driveAt(b.x, b.y, 0.8);
        }

        /** Set once the robot stands at the preset spot this round. */
        boolean atScoreSpot;

        void score(TeleOpRun run) {
            SimDriver d = run.driver;
            if (!atScoreSpot) {
                // a driver first goes where the turret camera sees our HIVE's tags (decision 13: no fix, no shot); with
                // the tag faces' planning default (straight down, [MEASURE FL-LOC-5]) the camera cannot see them from
                // close under the HIVE
                double[] spot = ManualPresets.presetSpot(run);
                double dist = run.driveTo(spot[0], spot[1], spot[2], 0.7);
                if (dist < 0.08 && run.speed() < 0.05 || inStateS(run) > 8.0) {
                    atScoreSpot = true;
                }
                return;
            }
            d.sticks(0.0, 0.0, 0.0);
            d.hold(scoreJob());
            if (run.held() == 0) {
                if (emptySinceNs == Long.MIN_VALUE) {
                    emptySinceNs = run.nowNs();
                }
            } else {
                emptySinceNs = Long.MIN_VALUE;
            }
            boolean empty = emptySinceNs != Long.MIN_VALUE && (run.nowNs() - emptySinceNs) * 1e-9 > 0.5;
            if (empty || inStateS(run) > 23.0) {
                atScoreSpot = false;
                to(run, S.COLLECT);
            }
        }
    }

    /** A FLOWER pull first, then {@link CollectThenScore}. */
    final class FlowerFirst extends CollectThenScore {
        private boolean pulled;
        private int flower = -1;
        private boolean atStandoff;
        private long pullNs = Long.MIN_VALUE;
        /** The standoff from the FLOWER axis to the robot center before the LT hold (m) [est]. */
        static final double STANDOFF_M = IntakeCapture.HALF_LENGTH_M + 0.40;

        FlowerFirst(Init init) {
            super("flowerFirst", "AUTO_SCORE", init, 4);
        }

        @Override
        public void decide(TeleOpRun run) {
            if (pulled || s == S.START) {
                super.decide(run);
                return;
            }
            SimDriver d = run.driver;
            d.mode(mode);
            FlowerDrain fd = run.balls.drain();
            if (flower < 0) {
                flower = nearestFlower(run, fd);
                if (flower < 0) {
                    pulled = true;
                    return;
                }
            }
            if (!atStandoff) {
                double[] p = standoff(run, fd, flower);
                double dist = run.driveTo(p[0], p[1], p[2], 0.7);
                if (dist < 0.04 && Math.abs(TeleOpRun.wrap(p[2] - run.heading())) < StrictMath.toRadians(3.0)
                        && run.speed() < 0.05) {
                    atStandoff = true;
                    pullNs = run.nowNs();
                    d.sticks(0.0, 0.0, 0.0);
                }
                return;
            }
            d.sticks(0.0, 0.0, 0.0);
            d.hold("ELEMENT_ASSIST");
            double inPull = (run.nowNs() - pullNs) * 1e-9;
            boolean done = run.held() >= 4 && fd.bedBalls == 0 && inPull > 1.0;
            if (done || inPull > 15.0) {
                d.release("ELEMENT_ASSIST");
                pulled = true;
                to(run, run.held() > 0 ? S.SCORE : S.COLLECT);
            }
        }

        static int nearestFlower(TeleOpRun run, FlowerDrain fd) {
            int best = -1;
            double bestD = Double.MAX_VALUE;
            for (int f = 0; f < FlowerDrain.FLOWERS; f++) {
                if (fd.pollen[f] <= 0) {
                    continue;
                }
                double d = Math.hypot(fd.axisX[f] - run.x(), fd.axisY[f] - run.y());
                if (d < bestD) {
                    bestD = d;
                    best = f;
                }
            }
            return best;
        }

        /** The standoff pose in front of FLOWER {@code f}: on the line from the field center, facing the axis. */
        static double[] standoff(TeleOpRun run, FlowerDrain fd, int f) {
            double mid = org.firstinspires.ftc.teamcode.config.generated.FieldConfig.FIELD_SIZE_M / 2.0;
            double h = StrictMath.atan2(fd.axisY[f] - mid, fd.axisX[f] - mid);
            return new double[]{fd.axisX[f] - STANDOFF_M * StrictMath.cos(h), fd.axisY[f] - STANDOFF_M * StrictMath.sin(h),
                    h};
        }
    }

    /** From {@code leftS} seconds left: let go of everything and hold the park job (D-pad down). */
    final class ParkAt implements DriverPolicy {
        private final DriverPolicy base;
        private final double leftS;
        private boolean parking;

        ParkAt(DriverPolicy base, double leftS) {
            this.base = base;
            this.leftS = leftS;
        }

        @Override
        public String name() {
            return base.name() + "+parkAt" + (int) leftS;
        }

        @Override
        public void init(TeleOpRun run) {
            base.init(run);
        }

        @Override
        public void decide(TeleOpRun run) {
            if (run.leftS() > leftS) {
                base.decide(run);
                return;
            }
            if (!parking) {
                run.driver.releaseAll();
                parking = true;
            }
            run.driver.sticks(0.0, 0.0, 0.0);
            run.driver.hold("PARK");
        }
    }

    /** MANUAL presets (see the interface comment). */
    final class ManualPresets extends CollectThenScore {
        private boolean atSpot;

        ManualPresets(Init init) {
            super("manualPresets", "MANUAL", init, 3);
        }

        @Override
        void score(TeleOpRun run) {
            SimDriver d = run.driver;
            double[] spot = presetSpot(run);
            if (!atSpot) {
                d.release("FIRE_PRESET");
                double dist = run.driveTo(spot[0], spot[1], spot[2], 0.7);
                if (dist < 0.04 && Math.abs(TeleOpRun.wrap(spot[2] - run.heading())) < StrictMath.toRadians(2.0)
                        && run.speed() < 0.03) {
                    atSpot = true;
                }
                if (inStateS(run) > 20.0) {
                    to(run, S.COLLECT);
                }
                return;
            }
            d.sticks(0.0, 0.0, 0.0);
            d.hold("FIRE_PRESET");
            if (run.held() == 0) {
                if (emptySinceNs == Long.MIN_VALUE) {
                    emptySinceNs = run.nowNs();
                }
            }
            boolean empty = emptySinceNs != Long.MIN_VALUE && (run.nowNs() - emptySinceNs) * 1e-9 > 0.5;
            if (empty || inStateS(run) > 25.0) {
                atSpot = false;
                to(run, S.COLLECT);
            }
        }

        /** 39 in out from our up CELL's aim point along its outward normal, the robot's back to the CELL. */
        static double[] presetSpot(TeleOpRun run) {
            int hive = run.alliance == org.firstinspires.ftc.teamcode.game.Alliance.BLUE ? Hives.BLUE : Hives.RED;
            boolean audUp = run.balls.hives().audUpAt(hive, run.nowNs());
            CellContact.Cell cell = ShotRig.fieldCell(audUp ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP);
            double h = StrictMath.atan2(cell.ny, cell.nx);
            return new double[]{cell.aimX + PRESET_RANGE_M * StrictMath.cos(h),
                    cell.aimY + PRESET_RANGE_M * StrictMath.sin(h), h};
        }
    }

    /** See {@link #keepPushing} and {@link #liftUpThenPush}. */
    final class KeepPushing implements DriverPolicy {
        private final DriverPolicy base;
        private final double pushLeftS;
        private final double[] liftLeftS;
        private boolean lifting;

        KeepPushing(DriverPolicy base, double pushLeftS, double[] liftLeftS) {
            this.base = base;
            this.pushLeftS = pushLeftS;
            this.liftLeftS = liftLeftS;
        }

        @Override
        public String name() {
            return base.name() + "+push" + (int) pushLeftS;
        }

        @Override
        public void init(TeleOpRun run) {
            base.init(run);
        }

        @Override
        public void decide(TeleOpRun run) {
            double left = run.leftS();
            if (liftLeftS != null && left <= liftLeftS[0] && !lifting) {
                run.driver.releaseAll();
                lifting = true;
            }
            if (left <= pushLeftS) {
                run.driver.hold("COLLECT");
                run.driver.sticks(0.8, 0.3, 0.2);       // a hard push (over the 0.6 takeover level)
            } else if (lifting) {
                run.driver.sticks(0.0, 0.0, 0.0);
            } else {
                base.decide(run);
            }
            if (lifting) {
                run.driver.hold("LIFT_UP");
            }
        }
    }

    /** See {@link #latePull}. */
    final class LatePull implements DriverPolicy {
        private final Init init;
        private final double leftS;
        private int flower = -1;
        private boolean started;

        LatePull(Init init, double leftS) {
            this.init = init;
            this.leftS = leftS;
        }

        @Override
        public String name() {
            return "latePull" + (int) leftS;
        }

        @Override
        public void init(TeleOpRun run) {
            init.run(run);
        }

        @Override
        public void decide(TeleOpRun run) {
            SimDriver d = run.driver;
            d.mode("AUTO_SCORE");
            if (!started) {
                d.press("DRIVE_FRAME");
                started = true;
            }
            FlowerDrain fd = run.balls.drain();
            if (flower < 0) {
                flower = FlowerFirst.nearestFlower(run, fd);
            }
            if (flower < 0) {
                return;
            }
            double[] p = FlowerFirst.standoff(run, fd, flower);
            if (run.leftS() > leftS) {
                run.driveTo(p[0], p[1], p[2], 0.7);       // wait at the standoff
                return;
            }
            d.sticks(0.0, 0.0, 0.0);
            d.hold("ELEMENT_ASSIST");
        }
    }
}
