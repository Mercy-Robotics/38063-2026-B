package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

import static org.firstinspires.ftc.teamcode.sim.Scenarios.*;

import java.util.SplittableRandom;

/** Localization runs: the test routes, fusion disturbances, auto-spin races, and the match, scored against truth. */
public final class LocScenarios {
    private LocScenarios() {
    }

    /** The route heading: the camera (turret at 0 looks backward) faces the red audience CELL's tags. */
    public static final double ROUTE_HEADING = -StrictMath.PI / 2.0;
    /** Route row (m): 0.75 m short of the red audience tag row, so the tags stay in view. */
    public static final double ROUTE_Y = FieldConfig.FIELD_SIZE_M / 2.0 - FieldConfig.HIVE_TAG_ROW_UP_OUT_M - 0.75;
    /** The route's x span (F, m): it ends in view of the red HIVE. The blue one, rear side up, shows the audience no tag. */
    public static final double ROUTE_X0 = FieldConfig.HIVE_RED_CENTER_X_M + 1.6;
    public static final double ROUTE_X1 = FieldConfig.HIVE_RED_CENTER_X_M - 0.2;
    /** The second leg (m), toward the red wall so the front sensor reads it close. */
    public static final double ROUTE_L_DROP_M = 0.35;
    /** INIT before START: 6 s, room for a handled confirm, a zero, and the R2 nudge 3 s later. */
    public static final int INIT_LOOPS = 300;
    /** The INIT loop of the confirm in the races (0.4 s in). */
    public static final int CONFIRM_LOOP = 20;

    /** The straight route: one 1.8 m leg along the row. */
    public static double[][] straight() {
        return new double[][]{{ROUTE_X0, ROUTE_Y}, {ROUTE_X1, ROUTE_Y}};
    }

    /** The L-shaped route: the straight leg, then {@link #ROUTE_L_DROP_M} toward the red wall, heading held. */
    public static double[][] lShape() {
        return new double[][]{{ROUTE_X0, ROUTE_Y}, {ROUTE_X1, ROUTE_Y}, {ROUTE_X1, ROUTE_Y - ROUTE_L_DROP_M}};
    }

    /**
     * A test route as a drive step: legs at one heading, optionally ping-pong. The plan never asks for a turn, so
     * any turn in place is the robot's own.
     */
    public static final class Route implements DriveStep {
        public final PedroBridge bridge;
        private final double[][] points;
        private final double heading;
        private final boolean pingPong;
        private int leg = -1;
        private int dir = 1;
        private int legsEnded;
        private int timedOut;

        public Route(KineticPort kinetic, double[][] points, double heading, boolean pingPong) {
            bridge = new PedroBridge(kinetic);
            this.points = points;
            this.heading = heading;
            this.pingPong = pingPong;
        }

        @Override
        public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
            int legs = points.length - 1;
            if (state.matchPhase == MatchInputs.Phase.RUNNING && state.loopsSinceStart >= SquareRoute.START_LOOP
                    && !done()) {
                if (leg < 0) {
                    start(0);
                } else if (!bridge.pending()) {
                    LegEnd.State s = bridge.legState();
                    if (s == LegEnd.State.ARRIVED || s == LegEnd.State.TIMED_OUT) {
                        legsEnded++;
                        timedOut += s == LegEnd.State.TIMED_OUT ? 1 : 0;
                        int next = leg + dir;
                        if (next >= 0 && next < legs) {
                            start(next);
                        } else if (pingPong) {
                            dir = -dir;
                            start(leg);
                        } else {
                            leg = legs;
                        }
                    }
                }
            }
            bridge.step(in, state, ctx, out);
        }

        private void start(int k) {
            leg = k;
            double[] a = dir > 0 ? points[k] : points[k + 1];
            double[] b = dir > 0 ? points[k + 1] : points[k];
            Path p = PedroRig.line(a[0], a[1], heading, b[0], b[1], heading);
            bridge.follow(p, b[0], b[1], heading, LEG_BUDGET_S);
        }

        @Override
        public boolean following() {
            return bridge.following();
        }

        @Override
        public double headingErrorRad() {
            return bridge.headingErrorRad();
        }

        @Override
        public double pathTurnRadPerS() {
            return bridge.pathTurnRadPerS();
        }

        /** True once the last leg ended (never for a ping-pong route). */
        public boolean done() {
            return !pingPong && leg >= points.length - 1;
        }

        /** Legs ended so far, and how many of them timed out. */
        public int legsEnded() {
            return legsEnded;
        }

        public int legsTimedOut() {
            return timedOut;
        }

        /** True once the first leg was requested. */
        public boolean started() {
            return leg >= 0;
        }

        /** The turn rate the plan asks for (rad/s): 0, the heading is held. */
        public double planOmega() {
            return 0.0;
        }

        /** The route's end point. */
        public double[] end() {
            return points[points.length - 1];
        }
    }

    /**
     * A localization run scored every loop against truth, logging each source's accept or reject as good or bad.
     */
    public static final class LocRun {
        public final MatchRunner runner;
        public final Route route;
        public final LocTruth truth = new LocTruth();
        public final LocTruth.Probe probe = new LocTruth.Probe();
        /** Every reject reason (and hold reason) seen since START. */
        public final java.util.Set<String> reasonsSeen = new java.util.TreeSet<>();
        /** Per loop since START: sim time (s), position error (m), and the distance driven so far (m). */
        public final LocTruth.Samples timeS = new LocTruth.Samples();
        public final LocTruth.Samples errM = new LocTruth.Samples();
        public final LocTruth.Samples distM = new LocTruth.Samples();
        /** Per tag decision: sim time (s) and 1 for accepted, 0 for rejected. */
        public final LocTruth.Samples tagDecisionS = new LocTruth.Samples();
        public final LocTruth.Samples tagAccepted = new LocTruth.Samples();
        /** The loop's drive powers were all exactly 0 (the last loop). */
        public boolean drivePowerZero;
        /** R9: the pod heading drift injected from START (rad/s; 0 in the other races). */
        public double headingDriftRadPerS;
        /** The true turn from the start heading at START (rad). */
        public double turnAtStartRad;
        /** Loops since START with drive power exactly 0 while the localizer held the drive. */
        public long holdLoops;
        /** Accepted tag updates made with the wrong tilt state (a CELL nearer the other rest row). */
        public long wrongStateTagUpdates;
        /**
         * Accepted updates from tags anywhere in a swing; early frames are below the fit's noise and bounded by
         * {@link #badTagFixes30mm}.
         */
        public long movingCellTagUpdates;
        /** The largest off-row distance (m) of a moving-CELL tag in an accepted frame (TagCamera.truthOffStateM). */
        public double maxAcceptedOffStateM;
        /** Accepted tag updates whose error after the update was over 30 mm. */
        public long badTagFixes30mm;
        /** Accepted wall updates from a blocked or read-through reading. */
        public long badWallAccepts;
        /** The largest per-loop step of the fused pose not explained by the true motion (m). */
        public double maxJumpM;
        /** Sim time (s) the Pinpoint first read READY after START (NaN until then), and tag fixes accepted before it. */
        public double odomReadyS = Double.NaN;
        public long tagFixesBeforeReady;
        private long lastNs = -1;
        private long lastFrameKey = Long.MIN_VALUE;
        private final double[] lastWallAge = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY,
                Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
        private double lastFixAge = Double.POSITIVE_INFINITY;
        private double lastEstX = Double.NaN;
        private double lastEstY;
        private double lastTrueX;
        private double lastTrueY;
        private double dist;
        /** Each reject reason's count at START (every source's refusals, not just the loop's last one). */
        private long[] reasonBase;

        LocRun(MatchRunner runner, Route route) {
            this.runner = runner;
            this.route = route;
        }

        public SimWorld world() {
            return runner.world;
        }

        /** One loop, then the score: truth pose, the probe, decisions, and the turned-in-place detector. */
        public void loop() {
            runner.loop();
            SimWorld w = runner.world;
            SimChassis c = w.chassis;
            RobotState st = runner.robot.state();
            Inputs in = runner.robot.inputs();
            probe.read(st);
            long now = w.nowNs();
            double nowS = w.nowS();
            double dt = lastNs < 0 ? 0.0 : (now - lastNs) * 1e-9;
            lastNs = now;
            boolean running = st.matchPhase == MatchInputs.Phase.RUNNING;
            // a turn by hand (a scenario's own disturbance) is not the robot turning in place
            truth.spin(nowS, dt, w.disturbed ? 0.0 : c.omegaRadPerS, StrictMath.hypot(c.vxMps, c.vyMps),
                    route.planOmega());
            DriveOutputs d = runner.robot.outputs().drive;
            boolean zero = true;
            for (int i = 0; i < DriveOutputs.WHEELS; i++) {
                zero &= d.power(i) == 0.0;
            }
            drivePowerZero = zero;
            if (!running) {
                lastFrameKey = in.limelight.frameKey;
                return;
            }
            if (zero && probe.driveHold) {
                holdLoops++;
            }
            truth.sample(c.xM, c.yM, c.headingRad, probe);
            double err = StrictMath.hypot(probe.xM - c.xM, probe.yM - c.yM);
            if (!Double.isNaN(lastEstX)) {
                dist += StrictMath.hypot(c.xM - lastTrueX, c.yM - lastTrueY);
                double jx = (probe.xM - lastEstX) - (c.xM - lastTrueX);
                double jy = (probe.yM - lastEstY) - (c.yM - lastTrueY);
                maxJumpM = Math.max(maxJumpM, StrictMath.hypot(jx, jy));
            }
            lastEstX = probe.xM;
            lastEstY = probe.yM;
            lastTrueX = c.xM;
            lastTrueY = c.yM;
            timeS.add(nowS);
            errM.add(err);
            distM.add(dist);
            if (!"NONE".equals(probe.lastReject) && !"null".equals(probe.lastReject)) {
                reasonsSeen.add(probe.lastReject);
            }
            // Counted per reason, because {@code lastReject} keeps only the loop's last refusal.
            org.firstinspires.ftc.teamcode.localization.QbLocalizer dm =
                    runner.robot.localization().localizer();
            org.firstinspires.ftc.teamcode.localization.RejectReason[] all =
                    org.firstinspires.ftc.teamcode.localization.RejectReason.values();
            if (reasonBase == null) {
                reasonBase = new long[all.length];
                for (int i = 0; i < all.length; i++) {
                    reasonBase[i] = dm.count(all[i]);
                }
            }
            for (int i = 0; i < all.length; i++) {
                if (dm.count(all[i]) > reasonBase[i]) {
                    reasonsSeen.add(all[i].name());
                }
            }
            if (probe.driveHold) {
                reasonsSeen.add(probe.holdReason);
            }
            if (Double.isNaN(odomReadyS) && in.odometry.status == org.firstinspires.ftc.teamcode.io.OdometryInputs.Status.READY) {
                odomReadyS = nowS;
            }
            double sigma = probe.positionSigmaM();
            boolean postGood = Double.isNaN(sigma) || err <= LocTruth.BAD_SIGMA * sigma;
            // Tags: one decision per new frame.
            if (in.limelight.frameKey != lastFrameKey) {
                lastFrameKey = in.limelight.frameKey;
                boolean frameGood = w.tagCamera == null || w.tagCamera.truthMovingMask == 0 && !w.disturbed;
                boolean accepted = probe.fixAgeS < lastFixAge && probe.fixAgeS <= dt + 0.06;
                if (accepted) {
                    truth.decision("tag", "ACCEPTED", frameGood && postGood);
                    if (w.tagCamera != null && w.tagCamera.truthMovingMask != 0) {
                        movingCellTagUpdates++;
                        maxAcceptedOffStateM = Math.max(maxAcceptedOffStateM, w.tagCamera.truthOffStateM);
                        if (w.tagCamera.truthWrongSide) {
                            wrongStateTagUpdates++;
                        }
                    }
                    if (err > 0.030) {
                        badTagFixes30mm++;
                    }
                    if (Double.isNaN(odomReadyS)) {
                        tagFixesBeforeReady++;
                    }
                } else if ("TAG".equals(probe.lastRejectKind)) {
                    truth.decision("tag", probe.lastReject, frameGood);
                }
                if (in.limelight.tagCount > 0) {             // a "good frame" holds tags
                    tagDecisionS.add(nowS);
                    tagAccepted.add(accepted ? 1.0 : 0.0);
                }
            }
            lastFixAge = probe.fixAgeS;
            // Walls: an accepted reading restarts its face's fix age.
            boolean wallsClean = true;
            for (int f = 0; f < 4; f++) {
                boolean clean = w.walls.blockedKind[f] == FieldBlockers.Kind.NONE && !w.walls.readThroughNow[f];
                wallsClean &= clean;
                if (probe.wallFixAgeS[f] < lastWallAge[f] && probe.wallFixAgeS[f] <= dt + 0.06) {
                    truth.decision("wall", "ACCEPTED", clean && postGood);
                    if (!clean) {
                        badWallAccepts++;
                    }
                }
                lastWallAge[f] = probe.wallFixAgeS[f];
            }
            if ("WALL".equals(probe.lastRejectKind)) {
                truth.decision("wall", probe.lastReject, wallsClean);
            }
        }

        /** {@code n} loops. */
        public void loops(int n) {
            for (int i = 0; i < n; i++) {
                loop();
            }
        }

        /** Loops until sim time {@code atS}. */
        public void runToS(double atS) {
            while (runner.world.nowS() < atS) {
                loop();
            }
        }

        /** START (AUTO RUNNING). */
        public void start() {
            runner.phase(MatchInputs.Phase.RUNNING);
        }

        /** Sim time (s) START will land at after {@code initLoops} INIT loops (20 ms each, IDEAL timing). */
        public static double startS(int initLoops) {
            return initLoops * 0.02;
        }

        /** The p95 position error (m) over loops with sim time in [fromS, toS); NaN when none. */
        public double errP95(double fromS, double toS) {
            LocTruth.Samples s = new LocTruth.Samples();
            for (int i = 0; i < timeS.count(); i++) {
                double t = timeS.at(i);
                if (t >= fromS && t < toS) {
                    s.add(errM.at(i));
                }
            }
            return s.quantile(0.95);
        }

        /** The position error (m) and the distance driven (m) at the first loop at or after {@code atS}. */
        public double errAt(double atS) {
            return valueAt(errM, atS);
        }

        public double distAt(double atS) {
            return valueAt(distM, atS);
        }

        private double valueAt(LocTruth.Samples v, double atS) {
            for (int i = 0; i < timeS.count(); i++) {
                if (timeS.at(i) >= atS) {
                    return v.at(i);
                }
            }
            return v.count() == 0 ? Double.NaN : v.at(v.count() - 1);
        }

        /** Tag frames decided from {@code atS} up to and including the first accepted one (-1 if none accepted). */
        public int framesToFirstAccept(double atS) {
            int n = 0;
            for (int i = 0; i < tagDecisionS.count(); i++) {
                if (tagDecisionS.at(i) < atS) {
                    continue;
                }
                n++;
                if (tagAccepted.at(i) > 0.5) {
                    return n;
                }
            }
            return -1;
        }
    }

    /** A route run in AUTO INIT: tags on, field blockers on, start at the route's first point. */
    public static LocRun locRoute(SimWorld.Options o, double[][] points, boolean pingPong, SimKineticPort kinetic) {
        return locRoute(o, points, pingPong, kinetic, SimTiming.Mode.IDEAL, null);
    }

    /** {@link #locRoute(SimWorld.Options, double[][], boolean, SimKineticPort)} in {@code mode}, logged to {@code rec}. */
    public static LocRun locRoute(SimWorld.Options o, double[][] points, boolean pingPong, KineticPort kinetic,
                                  SimTiming.Mode mode, org.firstinspires.ftc.teamcode.logging.InputRecorder rec) {
        o.start(points[0][0], points[0][1], ROUTE_HEADING).tags(true).fieldBlockers(true);
        Route route = new Route(kinetic, points, ROUTE_HEADING, pingPong);
        RobotHooks hooks = new RobotHooks().withDrive(route);
        if (rec != null) {
            hooks = hooks.withRecorder(rec);
        }
        MatchRunner r = new MatchRunner(o, mode, kinetic, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);
        return new LocRun(r, route);
    }

    /** The fusion scenarios, each with its expected reject reasons. */
    public enum Fusion {
        /** A 0.3 m/s side shove for 0.3 s: no new reasons; p95 30 mm or less within 1 s. */
        SHOVE(),
        /** Pods lifted on a bump: ROBOT_TILTED on tags, walls rejected, no shot. */
        BUMP("ROBOT_TILTED", "OUTSIDE_GATE", "INCONSISTENT"),
        /**
         * Turret slewing at full speed: TURNING_TOO_FAST (camera yaw rate is checked first) and no accepted fix
         * over 30 mm.
         */
        TURRET_SLEW("TURNING_TOO_FAST"),
        /** Tags blocked for 3 s: NO_TAGS; coast error 2 mm per m driven or less. */
        TAGS_BLOCKED("NO_TAGS"),
        /** The HIVE tilting: TAG_ON_MOVING_CELL; zero wrong-state tag updates. */
        HIVE_TIP("TAG_ON_MOVING_CELL"),
        /** A Limelight reboot (2 s with no frames): LL_DISCONNECTED; first lock within 2 good frames. */
        LL_REBOOT("LL_DISCONNECTED"),
        /** A 150 ms latency spike: STALE; no pose jump over 0.5 in. */
        LATENCY_SPIKE("STALE"),
        /** The Pinpoint not READY at START: ODOM_NOT_READY; no tag fold before READY. */
        PINPOINT_NOT_READY("ODOM_NOT_READY"),
        /** A wall sensor blocked by a ball: BLOCKED; zero accepted updates from it. */
        WALL_BALL("BLOCKED");

        public final String[] expected;

        Fusion(String... expected) {
            this.expected = expected;
        }
    }

    /** When the 6.13 disturbance lands: 1.5 s after START, mid-route. */
    public static final double FUSION_AT_AFTER_START_S = 1.5;

    /** A 6.13 scenario on the L route, the disturbance mid-path; returned in INIT, its events scheduled. */
    public static LocRun fusion(Fusion f, long seed, SimKineticPort kinetic) {
        return fusion(f, seed, kinetic, -1);
    }

    /** {@link #fusion(Fusion, long, SimKineticPort)} with {@code QbTuning.Loc.EST_MODE} = {@code estMode}. */
    public static LocRun fusion(Fusion f, long seed, SimKineticPort kinetic, int estMode) {
        SimWorld.Options o = new SimWorld.Options().seed(seed).estMode(estMode);
        LocRun run = locRoute(o, lShape(), false, kinetic);
        SimWorld w = run.world();
        double t = LocRun.startS(INIT_LOOPS) + FUSION_AT_AFTER_START_S;
        switch (f) {
            case SHOVE:
                w.at(t, () -> w.hand(0.0, 0.3, 0.0, 0.3, false));
                break;
            case BUMP:
                w.at(t, () -> w.bump(0.2, StrictMath.toRadians(8.0)));
                break;
            case TURRET_SLEW:
                w.at(t, () -> w.turretSlew(2.0));
                break;
            case TAGS_BLOCKED:
                w.tagCamera.blind(t, t + 3.0);
                break;
            case HIVE_TIP:
                // The red HIVE's tags are in view 1.5 s after START on the L route.
                w.hives.tip(HivePlant.RED, (long) (t * 1e9));
                break;
            case LL_REBOOT:
                w.tagCamera.reboot(t, t + 2.0);
                break;
            case LATENCY_SPIKE:
                w.tagCamera.latencySpike(t, t + 1.0, 150.0);
                break;
            case PINPOINT_NOT_READY:
                w.at(LocRun.startS(INIT_LOOPS) - 0.1, () -> w.pinpoint.requestRecalibrate());
                break;
            case WALL_BALL: {
                // A NECTAR on the floor 0.3 m left of the L's corner, so the left cone sweeps over it.
                FieldBlockers b = w.blockers();
                double[] corner = lShape()[1];
                b.addBall(corner[0] + FieldBlockers.ROBOT_SIDE_M / 2.0 + 0.3, corner[1],
                        FieldConfig.PIECE_NECTAR_DIAMETER_M);
                break;
            }
            default:
                break;
        }
        return run;
    }

    /** The auto-spin races, with the hold reasons each may end in (empty: it must drive the route). */
    public enum Race {
        /** Hands on at the confirm: turning 5 to 180 deg/s and back to its spot, stopping 0 to 1.5 s after it. */
        R1(),
        /** Bumped after the zero: a 10 deg nudge 3 s after it. AUTO holds: the robot is no longer where it was set. */
        R2("GATE_HEADING_OFF", "START_POSE_NOT_SEEN"),
        /** Carried in the air: pods still, the gyro turning 20 deg/s, then set down. */
        R3("GATE_HEADING_OFF"),
        /** R1 with the gyro guard forced off (DISABLE_GYRO_GUARD): the spin must appear. */
        R4(),
        /** PLAY during a zero: START inside CALIBRATING. */
        R5("ODOM_NOT_READY", "START_POSE_NOT_SEEN", "GATE_GYRO", "GATE_ODOM"),
        /** Restart in INIT: a 2 s unplug while handled; settings lost (even seeds) or kept (odd seeds). */
        R6("GATE_HEADING_OFF"),
        /** Restart mid-AUTO: a 0.3 s power loss 2 s after START, settings lost. */
        R7("PINPOINT_LOST", "POSE_UNTRUSTED", "HEADING_SUSPECT", "HEADING_DISAGREE"),
        /** Scattered bad reads at 1 in 10, 1 in 3, or 1 in 2 (seed mod 3): the last two hold. */
        R8("ODOM_UNRELIABLE", "GATE_ODOM"),
        /** Slow drift: 1 to 5 deg/s of pod heading from START. */
        R9("HEADING_DISAGREE", "SPIN_WATCHDOG", "HEADING_SUSPECT", "GATE_IMU_DISAGREE", "GATE_HEADING_OFF",
                "GATE_TURNING_AT_REST"),
        /** The IMU frozen for the whole INIT during R1. */
        R10();

        public final String[] holds;

        Race(String... holds) {
            this.holds = holds;
        }

        /** The PR set; R9 is in it so a missed hold shows in every PR. */
        public boolean inPrSet() {
            return this == R1 || this == R3 || this == R5 || this == R6 || this == R8 || this == R9;
        }
    }

    /** The R8 fault rate of {@code seed}: 1 in 10, 1 in 3, or 1 in 2 (every 10th, 3rd, or 2nd read). */
    public static double r8FailP(long seed) {
        int k = (int) Math.floorMod(seed, 3L);
        return k == 0 ? 0.1 : k == 1 ? 1.0 / 3.0 : 0.5;
    }

    /**
     * True when the race must drive its route for {@code seed}: R1, R10, R8 at 1 in 10, and R3 and R6 left within
     * 4 deg of the start heading. R5 and R7 may drive or hold; R4 is the control run.
     */
    public static boolean mustDrive(Race r, long seed, double turnAtStartRad) {
        switch (r) {
            case R1:
            case R10:
                return true;
            case R3:
            case R6:
                return Math.abs(turnAtStartRad) < StrictMath.toRadians(4.0);
            case R8:
                return r8FailP(seed) < 0.2;
            default:
                return false;
        }
    }

    /**
     * True when the race must end holding with one of {@link Race#holds}: R8 at 1 in 3 and 1 in 2, R9, and R3 and R6 left
     * over 6 deg from the start heading (the gate's limit is 5 deg).
     */
    public static boolean mustHold(Race r, long seed, double turnAtStartRad) {
        if (r == Race.R3 || r == Race.R6) {
            return Math.abs(turnAtStartRad) > StrictMath.toRadians(6.0);
        }
        return r == Race.R8 ? r8FailP(seed) > 0.2 : r == Race.R9 || r == Race.R2;
    }

    /**
     * An auto-spin race, returned in INIT with its events scheduled; the handling after the INIT confirm has a
     * random length per seed.
     */
    public static LocRun race(Race race, long seed, SimKineticPort kinetic) {
        SplittableRandom rnd = new SplittableRandom(seed * 1_000_003L + race.ordinal());
        SimWorld.Options o = new SimWorld.Options().seed(seed);
        if (race == Race.R8) {
            // Scattered faults about every Nth read (gap N +/- N/2): 1 in 10 never trips the fault window, 1 in 3
            // and 1 in 2 do.
            int every = (int) Math.round(1.0 / r8FailP(seed));
            o.pinpointReadFailEvery(every, (int) Math.floorMod(seed * 7L, (long) every));
        }
        LocRun run = locRoute(o, straight(), false, kinetic);
        SimWorld w = run.world();
        double confirm = CONFIRM_LOOP * 0.02;
        w.at(confirm, () -> run.runner.robot.seedPose(o.startXM, o.startYM, o.startHeadingRad));
        double start = LocRun.startS(INIT_LOOPS);
        double offset = rnd.nextDouble() * 1.5;
        double rate = StrictMath.toRadians(5.0 + rnd.nextDouble() * 175.0) * (rnd.nextBoolean() ? 1.0 : -1.0);
        switch (race) {
            case R1:
            case R4:
            case R10:
                if (race == Race.R10) {
                    w.at(0.0, () -> w.imu.inject(ImuPlant.Fault.FROZEN));
                }
                // The driver jostles the robot across the confirm and leaves it on its spot.
                w.at(confirm, () -> w.handAndBack(0.0, 0.0, rate, offset));
                break;
            case R2:
                // The zero is taken after 1 s still from the confirm; the nudge lands 3 s after that.
                w.at(confirm + 1.25 + 3.0 + offset * 0.2, () -> w.hand(0.0, 0.0,
                        StrictMath.toRadians(10.0) / 0.2, 0.2, false));
                break;
            case R3:
                w.at(confirm, () -> w.hand(0.0, 0.0, StrictMath.toRadians(20.0), 0.5 + offset, true));
                break;
            case R5:
                w.at(start - 0.05, () -> w.pinpoint.requestRecalibrate());
                break;
            case R6: {
                boolean keep = (seed & 1L) == 1L;
                w.at(confirm, () -> {
                    w.pinpoint.injectLoss(2.0, true, keep);
                    w.hand(0.0, 0.0, rate, offset, false);
                });
                break;
            }
            case R7:
                w.at(start + 2.0, () -> w.pinpoint.injectLoss(0.3, true, false));
                break;
            case R9: {
                double drift = StrictMath.toRadians(1.0 + rnd.nextDouble() * 4.0);
                run.headingDriftRadPerS = drift;
                w.at(start, () -> w.pinpoint.headingFaultRadPerS = drift);
                break;
            }
            default:
                break;
        }
        return run;
    }

    /** Runs the INIT of a localization run to START, then {@code seconds} of AUTO. */
    public static void runAuto(LocRun run, double seconds) {
        run.loops(INIT_LOOPS);
        run.turnAtStartRad = StrictMath.IEEEremainder(
                run.world().chassis.headingRad - run.world().options.startHeadingRad, 2.0 * StrictMath.PI);
        run.start();
        run.runToS(LocRun.startS(INIT_LOOPS) + seconds);
    }

    /** The 160 s match of {@code LocSimTest}. */
    public static final double LOC_MATCH_S = 160.0;
    /** The seed (of 20) that also gets the pod-heading fault. */
    public static final long LOC_MATCH_HEADING_FAULT_SEED = 7L;

    /**
     * The 160 s match: the L route back and forth with slips, camera noise, a HIVE TIP, dropouts, a partner robot,
     * a read-through, a bump, and (seed 7) a pod-heading fault.
     */
    public static LocRun locMatch(long seed, SimKineticPort kinetic) {
        return locMatch(seed, kinetic, -1);
    }

    /** {@link #locMatch(long, SimKineticPort)} with {@code QbTuning.Loc.EST_MODE} = {@code estMode} ({@link ModeCompare}). */
    public static LocRun locMatch(long seed, SimKineticPort kinetic, int estMode) {
        SplittableRandom rnd = new SplittableRandom(seed ^ 0x5DEECE66DL);
        SimWorld.Options o = new SimWorld.Options().seed(seed).pinpointScaleError(0.01).estMode(estMode);
        LocRun run = locRoute(o, lShape(), true, kinetic);
        SimWorld w = run.world();
        double s0 = LocRun.startS(INIT_LOOPS);
        for (int i = 0; i < 4; i++) {
            double at = s0 + 15.0 + 30.0 * i + rnd.nextDouble() * 10.0;
            double dx = (rnd.nextDouble() - 0.5) * 20.0;
            double dy = (rnd.nextDouble() - 0.5) * 20.0;
            w.at(at, () -> w.pinpoint.injectSlip(dx, dy, 0.0));
        }
        w.hives.tip(HivePlant.RED, (long) ((s0 + 40.0) * 1e9));
        w.tagCamera.dropout(s0 + 70.0, s0 + 71.0);
        w.tagCamera.dropout(s0 + 120.0, s0 + 120.5);
        w.walls.readThrough(WallRays.RIGHT, s0 + 90.0, s0 + 91.0, 0.6);
        // A parked partner robot beside the L's corner, in the left sensor's cone.
        w.blockers().addRobot(ROUTE_X1 + 0.5 + FieldBlockers.ROBOT_SIDE_M / 2.0, ROUTE_Y, 0.0);
        w.at(s0 + 55.0, () -> w.bump(0.2, StrictMath.toRadians(6.0)));
        if (seed == LOC_MATCH_HEADING_FAULT_SEED) {
            w.at(s0 + 100.0, () -> w.pinpoint.headingFaultRadPerS = StrictMath.toRadians(0.5));
            w.at(s0 + 110.0, () -> w.pinpoint.headingFaultRadPerS = 0.0);
        }
        return run;
    }
}
