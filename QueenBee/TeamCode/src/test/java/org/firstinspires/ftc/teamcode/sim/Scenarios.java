package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.api.Paths;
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

import java.util.SplittableRandom;

/**
 * The M1 scenarios (M1-PLAN.md 5.3): {@code init-still}, {@code idle}, {@code drive-quiet}, and {@code drive-square}.
 * Each builds a {@link MatchRunner} with the real {@code Robot}; the driving ones plug {@link PedroBridge} in as the
 * drive step (the M1 default is {@code SticksDrive}).
 * <p>
 * M3 (M3-PLAN.md 6): a straight and an L-shaped test route that PedroBridge follows inside the loop ({@link Route}; the
 * AUTO program is M6), the TEST-PLAN.md 6.13 fusion scenarios ({@link Fusion}), the 6.14 auto-spin races
 * ({@link Race}), and the LOCALIZATION.md 18.2 160 s match ({@link #locMatch}). Each returns a {@link LocRun} that
 * scores every loop against the truth ({@link LocTruth}). Disturbance times are sim seconds; the seed picks the random
 * parts. Every number here is a scenario setting [est], not a robot value.
 */
public final class Scenarios {
    /** The square's corner (F, m) and side. */
    public static final double SQUARE_X0 = 0.9;
    public static final double SQUARE_Y0 = 0.9;
    public static final double SQUARE_SIDE_M = 1.2;
    /** Each leg's time budget on the loop clock (s). */
    public static final double LEG_BUDGET_S = 6.0;

    private Scenarios() {
    }

    /** A runner with sticks drive (zero sticks), ready in INIT. */
    public static MatchRunner sticks(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        return new MatchRunner(o, mode, kinetic, new RobotHooks());
    }

    /** {@code init-still}: INIT, robot still, nothing moves. */
    public static MatchRunner initStill(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.phase(MatchInputs.Phase.INIT);
        return r;
    }

    /** {@code idle}: TeleOp RUNNING, still, sticks at zero, far from walls. */
    public static MatchRunner idle(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        MatchRunner r = sticks(o, mode, kinetic);
        r.loops(20);                                          // INIT until the Pinpoint is READY
        r.phase(MatchInputs.Phase.RUNNING);
        return r;
    }

    /** A runner whose drive step is a {@link PedroBridge}; returned with its bridge. */
    public static final class PedroRun {
        public final MatchRunner runner;
        public final PedroBridge bridge;

        PedroRun(MatchRunner runner, PedroBridge bridge) {
            this.runner = runner;
            this.bridge = bridge;
        }

        /**
         * Requests a straight leg to (x, y, heading) and runs loops until {@link LegEnd} ends it (ARRIVED or TIMED_OUT);
         * returns the final leg state.
         */
        public LegEnd.State leg(double x0, double y0, double h0, double x1, double y1, double h1) {
            Path p = PedroRig.line(x0, y0, h0, x1, y1, h1);
            bridge.follow(p, x1, y1, h1, LEG_BUDGET_S);
            int guard = (int) ((LEG_BUDGET_S + 2.0) / 0.01);
            for (int i = 0; i < guard; i++) {
                runner.loop();
                if (!bridge.pending()) {
                    LegEnd.State s = bridge.legState();
                    if (s == LegEnd.State.ARRIVED || s == LegEnd.State.TIMED_OUT) {
                        return s;
                    }
                }
            }
            return bridge.legState();
        }
    }

    /** A Pedro-driven runner in INIT (the caller starts it). */
    public static PedroRun pedro(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        PedroBridge bridge = new PedroBridge(kinetic);
        MatchRunner r = new MatchRunner(o, mode, kinetic, new RobotHooks().withDrive(bridge));
        return new PedroRun(r, bridge);
    }

    /**
     * {@code drive-quiet}: RUNNING, a smooth serpentine under Pedro (four 2.4 m rows 0.6 m apart, x 0.6 to 3.0 m, y 0.6
     * to 2.4 m, facing along the path), about 11 m of continuous driving; no mechanisms (M1). The rows never cross, so
     * Pedro's closest-point search cannot jump ahead.
     */
    public static PedroRun driveQuiet(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic) {
        o.start(0.6, 0.6, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);                                  // staggered enables
        double lo = 0.6;
        double hi = 3.0;
        Path rows = Paths.through(PedroRig.pose(lo, 0.6, 0.0), PedroRig.pose(hi, 0.6, 0.0),
                PedroRig.pose(hi, 1.2, 0.0), PedroRig.pose(lo, 1.2, 0.0), PedroRig.pose(lo, 1.8, 0.0),
                PedroRig.pose(hi, 1.8, 0.0), PedroRig.pose(hi, 2.4, 0.0), PedroRig.pose(lo, 2.4, 0.0)).tangent();
        run.bridge.follow(rows, lo, 2.4, StrictMath.PI, 30.0);
        return run;
    }

    /**
     * {@code drive-square}: a 1.2 m square from (0.9, 0.9) at heading 0, four legs ended by {@link LegEnd}. Returns
     * the run after the last leg (the caller reads the truth).
     */
    public static PedroRun driveSquare(SimWorld.Options o, SimTiming.Mode mode, SimKineticPort kinetic,
                                       LegEnd.State[] legStates) {
        o.start(SQUARE_X0, SQUARE_Y0, 0.0);
        PedroRun run = pedro(o, mode, kinetic);
        run.runner.loops(20);
        run.runner.phase(MatchInputs.Phase.RUNNING);
        run.runner.loops(3);
        double s = SQUARE_SIDE_M;
        double[][] c = {{SQUARE_X0, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0}, {SQUARE_X0 + s, SQUARE_Y0 + s},
                {SQUARE_X0, SQUARE_Y0 + s}, {SQUARE_X0, SQUARE_Y0}};
        for (int i = 0; i < 4; i++) {
            legStates[i] = run.leg(c[i][0], c[i][1], 0.0, c[i + 1][0], c[i + 1][1], 0.0);
        }
        return run;
    }

    // =================================================================== M3: localization scenarios

    /** The route heading: the camera (turret at 0 looks backward) faces the red audience CELL's tags. */
    public static final double ROUTE_HEADING = -StrictMath.PI / 2.0;
    /** The route row (F, m): 0.75 m short of the red audience tag row (the tags stay inside the camera's view). */
    public static final double ROUTE_Y = FieldConfig.FIELD_SIZE_M / 2.0 - FieldConfig.HIVE_TAG_ROW_UP_OUT_M - 0.75;
    /** The route's x span (F, m), centered on the red HIVE. */
    public static final double ROUTE_X0 = FieldConfig.HIVE_RED_CENTER_X_M - 0.9;
    public static final double ROUTE_X1 = FieldConfig.HIVE_RED_CENTER_X_M + 0.9;
    /** The L's second leg (m, toward the red wall, so the front sensor reads it close: the wall-gated stretch). */
    public static final double ROUTE_L_DROP_M = 0.35;
    /** INIT loops before START: 6 s at 20 ms, room for a handled confirm, a zero, and the R2 nudge 3 s after it. */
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
     * A test route as a drive step (the {@link SquareRoute} pattern): legs between {@code points} at one heading,
     * started on the {@link SquareRoute#START_LOOP}th RUNNING loop and each next leg on the loop that finds the last
     * ARRIVED or TIMED_OUT; {@code pingPong} drives the route back and forth until the run ends (the 160 s match).
     * The plan never asks for a turn ({@link #planOmega} is 0), so any turn in place is the robot's own.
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
     * A localization run: the runner, its route, the truth score, and the fused-pose probe, advanced loop by loop. Each
     * loop it also logs the per-source decisions for the confusion matrix (a new Limelight frame: accepted when the fix
     * age restarted, else the loop's tag reject reason; a wall face: accepted when its fix age restarted; a wall reject:
     * the loop's wall reason), each scored good or bad from the plants' truth (a tag frame is good when no tag sat on a
     * moving CELL, the robot was not disturbed, and the error after an accepted update is under 3 sigma; a wall
     * reading is good when nothing blocked it and it did not read through a panel).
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
        /** Loops since START with drive power exactly 0 while the localizer held the drive. */
        public long holdLoops;
        /**
         * Accepted tag updates from a frame with a tag on a moving CELL nearer the other state's rest row than its
         * settled one (TagCamera.truthWrongSide): an update made with the wrong tilt state (8.7).
         */
        public long wrongStateTagUpdates;
        /**
         * Accepted updates from tags on a moving CELL at any point of the swing. The first frames of a swing move a tag
         * less than the fit can tell from noise (HIVE_FIT_SHARE); these are bounded by {@link #badTagFixes30mm}.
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
        /** Each reject reason's DriftMeter count at START (every source's refusals, not just the loop's last one). */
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
            // Every refusal of the loop, from the drift meter's per-reason counts (PoseState.lastReject keeps only the
            // loop's last one, so a wall BLOCKED and a tag DUPLICATE in one loop would hide the wall's).
            org.firstinspires.ftc.teamcode.localization.DriftMeter dm =
                    runner.robot.localization().localizer().driftMeter();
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
                if (in.limelight.tagCount > 0) {             // a "good frame" (6.13) holds tags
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

    /** The TEST-PLAN.md 6.13 fusion scenarios (LOCALIZATION.md 18.2 item 6), each with its expected reject reasons. */
    public enum Fusion {
        /** A side shove mid-path (0.3 m/s sideways for 0.3 s): no new reasons; p95 30 mm or less within 1 s. */
        SHOVE(),
        /** Pods lifted on a bump (0.2 s): ROBOT_TILTED on tag frames; walls OUTSIDE_GATE or INCONSISTENT; no shot. */
        BUMP("ROBOT_TILTED", "OUTSIDE_GATE", "INCONSISTENT"),
        /**
         * The turret slewing at full speed: TURNING_TOO_FAST (8.6 checks the camera yaw rate, robot plus turret, before
         * the turret's own rate, so a full-speed slew shows the first); no accepted fix over 30 mm.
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
                // the blue HIVE: its audience tags are the ones in the camera's view 1.5 s after START on the L route
                w.hives.tip(HivePlant.BLUE, (long) (t * 1e9));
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
                // A NECTAR on the floor 0.3 m off the left side (heading -90 deg: left is +x) at the L's corner; the
                // second leg drives away from it along -y, so the cone sweeps over it.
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

    /** The TEST-PLAN.md 6.14 auto-spin races, with the hold reasons each may end in (empty: it must drive the route). */
    public enum Race {
        /** Hands on at the confirm: turning 5 to 180 deg/s and back to its spot, stopping 0 to 1.5 s after it. */
        R1(),
        /** Bumped after the zero: a 10 deg nudge 3 s after it. */
        R2(),
        /** Carried in the air: pods still, the gyro turning 20 deg/s, then set down. */
        R3(),
        /** R1 with the gyro guard forced off (DISABLE_GYRO_GUARD): the spin must appear. */
        R4(),
        /** PLAY during a zero: START inside CALIBRATING. */
        R5("ODOM_NOT_READY", "START_POSE_NOT_SEEN", "GATE_GYRO", "GATE_ODOM"),
        /** Restart in INIT: a 2 s unplug while handled; settings lost (even seeds) or kept (odd seeds). */
        R6(),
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

        /** The PR set (6.14: R1, R5, R8; R9 added by the M3 review, a missed hold must show in every PR). */
        public boolean inPrSet() {
            return this == R1 || this == R5 || this == R8 || this == R9;
        }
    }

    /** The R8 fault rate of {@code seed}: 1 in 10, 1 in 3, or 1 in 2 (every 10th, 3rd, or 2nd read). */
    public static double r8FailP(long seed) {
        int k = (int) Math.floorMod(seed, 3L);
        return k == 0 ? 0.1 : k == 1 ? 1.0 / 3.0 : 0.5;
    }

    /**
     * True when the race must drive its route for {@code seed}: R1, R2, R3, R6, R10, and R8 at 1 in 10. R5 and R7 may
     * drive or hold; R4 is the control run.
     */
    public static boolean mustDrive(Race r, long seed) {
        switch (r) {
            case R1:
            case R2:
            case R3:
            case R6:
            case R10:
                return true;
            case R8:
                return r8FailP(seed) < 0.2;
            default:
                return false;
        }
    }

    /** True when the race must end holding with one of {@link Race#holds}: R8 at 1 in 3 and 1 in 2, and R9. */
    public static boolean mustHold(Race r, long seed) {
        return r == Race.R8 ? r8FailP(seed) > 0.2 : r == Race.R9;
    }

    /**
     * A 6.14 race on the straight route in AUTO; returned in INIT with its events scheduled. The robot is placed (seeded) at
     * loop 0 and the INIT confirm lands at {@link #CONFIRM_LOOP} ({@code Robot.seedPose} again, the confirm until
     * AutoSelector owns it, M6); the handling starts there and its length inside the first 1.5 s is random per seed.
     */
    public static LocRun race(Race race, long seed, SimKineticPort kinetic) {
        SplittableRandom rnd = new SplittableRandom(seed * 1_000_003L + race.ordinal());
        SimWorld.Options o = new SimWorld.Options().seed(seed);
        if (race == Race.R8) {
            // TEST-PLAN 6.7 "every 2nd or 3rd read": scattered faults about every Nth read (gap N +/- N/2), so 1 in 10
            // never reaches 6 of 20 and leaves the 10 clean loops GATE_ODOM needs, while 1 in 3 and 1 in 2 trip the
            // window. An independent 10% chance per read reaches 6 of 20 somewhere in a long run about half the time
            // (the risk LOCALIZATION 6.6.3 names; ODOM_FAULT_WINDOW is TUNE on the robot).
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
                // The driver's hands jostle the robot across the confirm and leave it on its spot (6.6.1: the zero waits
                // for still; a robot left off its spot is the moved-after-seed rule, PLACED, M6).
                w.at(confirm, () -> w.handAndBack(0.0, 0.0, rate, offset));
                break;
            case R2:
                // The zero is taken after 1 s still from the confirm (plus 0.25 s); the nudge lands 3 s after that.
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
        run.start();
        run.runToS(LocRun.startS(INIT_LOOPS) + seconds);
    }

    /** The 160 s match of {@code LocSimTest} (LOCALIZATION.md 18.2). */
    public static final double LOC_MATCH_S = 160.0;
    /** The seed (of 20) that also gets the pod-heading fault. */
    public static final long LOC_MATCH_HEADING_FAULT_SEED = 7L;

    /**
     * The LOCALIZATION.md 18.2 match: the L route back and forth for 160 s with Pinpoint scale error 1% and slip events,
     * the camera noise and latency model, a HIVE TIP at 40 s, Limelight dropouts, a partner robot by a wall sensor, a
     * clear-panel read-through, a bump that lifts the pods, and (seed 7) a pod-heading fault. Returned in INIT.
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
        // A parked partner robot beside the L's corner, in the left sensor's cone (heading -90 deg: left is +x).
        w.blockers().addRobot(ROUTE_X1 + 0.5 + FieldBlockers.ROBOT_SIDE_M / 2.0, ROUTE_Y, 0.0);
        w.at(s0 + 55.0, () -> w.bump(0.2, StrictMath.toRadians(6.0)));
        if (seed == LOC_MATCH_HEADING_FAULT_SEED) {
            w.at(s0 + 100.0, () -> w.pinpoint.headingFaultRadPerS = StrictMath.toRadians(0.5));
            w.at(s0 + 110.0, () -> w.pinpoint.headingFaultRadPerS = 0.0);
        }
        return run;
    }

    // =================================================================== M5: TeleOp match scenarios (sim/teleop)

    /** The M5 TeleOp scenario names (M5-PLAN.md 1.2 and 8). */
    public static final String TELEOP_AUTOSCORE_SOLO = "teleop-autoscore-solo";
    public static final String TELEOP_MANUAL = "teleop-manual";
    public static final String TELEOP_ENDGAME_PARK = "teleop-endgame-park-";
    public static final String TELEOP_EH_LOSS = "teleop-eh-loss";
    public static final String TELEOP_GATE_STUCK = "teleop-gate-stuck";
    public static final String TELEOP_JAM = "teleop-jam";
    public static final String TELEOP_FLOWER_PULL = "teleop-flower-pull";
    /** INIT before START in every TeleOp scenario (s): room for the INIT routine and its 1 s confirm. */
    public static final double TELEOP_INIT_S = 6.0;
    /** Loose POLLEN that AUTO left on our half in the TeleOp layouts [est]. */
    public static final int TELEOP_LOOSE_POLLEN = 10;
    /** The driver's seed is the run's seed with this salt (its own stream). */
    static final long DRIVER_SALT = 0x5D1F7E0BL;

    /**
     * The TeleOp wiring the sim runs, for {@code QB TeleOp} ({@code manualOpMode} false) or {@code QB Manual TeleOp}: the
     * production wiring ({@code RobotFactory.teleopHooks}: {@code DriverIntent} with {@code ForcedPark} at step 7, the
     * superstructure at steps 9 and 11, {@code TeleOpDrive} at step 10, the rumble and LED after step 9), on one inline
     * worker that the path service and the practice rebuild share ({@code Robot} steps it at step 12).
     */
    public static RobotHooks teleopHooks(KineticPort kinetic, boolean manualOpMode) {
        return org.firstinspires.ftc.teamcode.RobotFactory.teleopHooks(null, kinetic,
                manualOpMode ? org.firstinspires.ftc.teamcode.config.Bindings.OpMode.QB_MANUAL_TELEOP
                        : org.firstinspires.ftc.teamcode.config.Bindings.OpMode.QB_TELEOP,
                new RobotHooks().withInlineRebuild(true));
    }

    /** The TeleOp options: the ball world on (RED), tags, field blockers, per-seed spreads, the drawn shot truth. */
    public static SimWorld.Options teleopOptions(long seed) {
        SimWorld.Options o = new SimWorld.Options().seed(seed).spread(true).balls(true)
                .alliance(org.firstinspires.ftc.teamcode.game.Alliance.RED)
                .ballTruth(org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld.Kind.DRAWN)
                .tags(true).fieldBlockers(true);
        o.start(0.6, 1.2, 0.0);
        return o;
    }

    /** A TeleOp run in INIT (CHARGED timing), the robot preloaded with {@code preload} POLLEN; no field layout yet. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleop(String name, long seed, SimWorld.Options o,
            org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy policy, boolean manualOpMode, int preload,
            KineticPort kinetic) {
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, teleopHooks(kinetic, manualOpMode));
        r.kind(MatchInputs.Kind.TELEOP);
        r.phase(MatchInputs.Phase.INIT);
        // the AUTO hand-off's HIVE states (M6 builds the real hand-off; a TeleOp with no HIVE state has no shot target,
        // so its turret never turns the camera to the tags): ASSUMED, so the first fitting frames confirm them
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_RED, o.redHiveAudUp);
        r.robot.localization().hives().assume(org.firstinspires.ftc.teamcode.game.TagMap.HIVE_BLUE, o.blueHiveAudUp);
        // the team sets the turret on its ZERO stop before the INIT confirm (the policy's Init holds the confirm)
        r.world.placeTurretAtZeroStop();
        org.firstinspires.ftc.teamcode.sim.ball.BallWorld w = r.world.balls();
        for (int i = 0; i < preload; i++) {
            w.preload(org.firstinspires.ftc.teamcode.sim.ball.Ball.POLLEN,
                    org.firstinspires.ftc.teamcode.game.Alliance.RED);
        }
        org.firstinspires.ftc.teamcode.sim.teleop.SimDriver d = new org.firstinspires.ftc.teamcode.sim.teleop.SimDriver(
                r.parts.gamepads, new org.firstinspires.ftc.teamcode.sim.teleop.SimBindings(manualOpMode),
                seed ^ DRIVER_SALT);
        return new org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun(name, seed, r, d, policy);
    }

    /** The TeleOp field: both GARDENs (manual 10.3.1) and the loose POLLEN AUTO left on our half [est]. */
    static void teleopLayout(org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run) {
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.garden(run.balls,
                org.firstinspires.ftc.teamcode.game.Alliance.RED);
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.garden(run.balls,
                org.firstinspires.ftc.teamcode.game.Alliance.BLUE);
        org.firstinspires.ftc.teamcode.sim.ball.FieldBalls.looseAfterAuto(run.balls, run.seed, TELEOP_LOOSE_POLLEN);
    }

    /** {@code teleop-autoscore-solo}: AUTO_SCORE, {@code collectThenScore}, 2 preloaded, the TeleOp field. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopAutoScoreSolo(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_AUTOSCORE_SOLO + "-" + seed, seed,
                teleopOptions(seed), org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.parkAt(
                        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 2), 20.0),
                false, 2, k);
        teleopLayout(run);
        return run;
    }

    /** {@code teleop-manual}: MANUAL picked in INIT, {@code manualPresets}, 2 preloaded, the TeleOp field. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopManual(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_MANUAL + "-" + seed, seed,
                teleopOptions(seed), org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.manualPresets(2), false, 2,
                k);
        teleopLayout(run);
        return run;
    }

    /** Where the forced park starts from ({@code teleop-endgame-park-<from>}). */
    public enum ParkFrom {
        /** The far corner of the field from our LOADING ZONE. */
        FAR_SPOT,
        /** MANUAL with the lift held up from 0:30 to the takeover. */
        LIFT_UP,
        /** A partner robot standing on the nearest park spot (our LOADING ZONE's middle). */
        PARTNER_ON_SPOT,
        /** A FLOWER pull still draining at the takeover. */
        PULL_MID_DRAIN;

        public String scenario() {
            return TELEOP_ENDGAME_PARK + name().toLowerCase(java.util.Locale.ROOT).replace('_', '-');
        }
    }

    /** The partner's spot for {@link ParkFrom#PARTNER_ON_SPOT}: in our LOADING ZONE, against the wall (F, m, rad). */
    public static double[] partnerSpot() {
        double half = 0.5 * 18.0 * 0.0254;
        return new double[]{FieldConfig.ZONE_LOADING_RED_X_MIN_M + half,
                0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M), 0.0};
    }

    /**
     * {@code teleop-endgame-park-<from>}: the driver never parks and keeps pushing the sticks from 0:15 (the forced park
     * must ignore it); see {@link ParkFrom}.
     */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopEndgamePark(ParkFrom from, long seed,
                                                                                       KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy p;
        int preload = 2;
        switch (from) {
            case FAR_SPOT:
                o.start(FieldConfig.FIELD_SIZE_M - 0.5, 0.5, StrictMath.PI);
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.keepPushing(
                        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 2), 15.0);
                break;
            case LIFT_UP:
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.liftUpThenPush(
                        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.manualPresets(2), 30.0, 15.0);
                break;
            case PARTNER_ON_SPOT:
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.keepPushing(
                        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 2), 15.0);
                break;
            default:
                o.start(FieldConfig.FIELD_SIZE_M - 0.6, 1.2, StrictMath.PI);
                p = org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.latePull(18.0);
                preload = 0;
                break;
        }
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(from.scenario() + "-" + seed, seed, o, p,
                false, preload, k);
        teleopLayout(run);
        if (from == ParkFrom.PARTNER_ON_SPOT) {
            double[] s = partnerSpot();
            run.world.partnerRobot(s[0], s[1], s[2]);
        }
        return run;
    }

    /**
     * {@code teleop-eh-loss}: AUTO_SCORE with 4 preloaded; the EH's RS-485 cable is pulled at the first launch (mid
     * volley) for {@code downS} seconds by {@code HubLinkPlant} (every EH call times out), then plugged back in.
     */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopEhLoss(long seed, double downS,
                                                                                 KineticPort k) {
        final org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_EH_LOSS + "-" + seed, seed,
                teleopOptions(seed),
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 4), false, 4, k);
        teleopLayout(run);
        final long[] pulledNs = {Long.MIN_VALUE};
        run.perLoop(() -> {
            if (pulledNs[0] == Long.MIN_VALUE && run.balls.launcher().launches >= 1) {
                pulledNs[0] = run.nowNs();
                run.world.ehPulled();
            } else if (pulledNs[0] != Long.MIN_VALUE && !run.world.ehFresh()
                    && run.nowNs() - pulledNs[0] >= (long) (downS * 1e9)) {
                run.world.ehRestored();
            }
        });
        return run;
    }

    /** {@code teleop-gate-stuck}: AUTO_SCORE with 4 preloaded and the gate crank stuck from the start. */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopGateStuck(long seed, KineticPort k) {
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_GATE_STUCK + "-" + seed, seed,
                teleopOptions(seed),
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.collectThenScore("AUTO_SCORE", 4), false, 4, k);
        run.balls.gate().stuck = true;
        return run;
    }

    /**
     * {@code teleop-jam}: an empty robot with one POLLEN on the tile ahead of its mouth and a wedge in the lane that frees
     * after {@code freesAfter} reverse bursts (0: never; TEST-PLAN.md 6.7 jam).
     */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopJam(long seed, int freesAfter,
                                                                              KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun run = teleop(TELEOP_JAM + "-" + seed, seed, o,
                org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.idle("AUTO_SCORE", 0), false, 0, k);
        // touching the front face, in the capture zone: the driver only holds COLLECT, the robot never drives to it
        double ahead = org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture.HALF_LENGTH_M
                + FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        run.balls.spawn(org.firstinspires.ftc.teamcode.sim.ball.Ball.POLLEN,
                org.firstinspires.ftc.teamcode.game.Alliance.RED, o.startXM + ahead, o.startYM);
        run.balls.path().wedged = true;
        run.balls.path().wedgeFreesAfter = freesAfter;
        return run;
    }

    /**
     * {@code teleop-flower-pull}: {@code flowerFirst} from near the red-wall FLOWER; {@code preload} POLLEN aboard
     * (1 or more: the pull must be refused) and the count entered unless {@code countEntered} is false (the pockets are
     * not known empty: refused).
     */
    public static org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun teleopFlowerPull(long seed, int preload,
                                                                                      boolean countEntered,
                                                                                      KineticPort k) {
        SimWorld.Options o = teleopOptions(seed);
        o.start(0.9, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, StrictMath.PI);
        org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy p = countEntered
                ? org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.flowerFirst(preload)
                : org.firstinspires.ftc.teamcode.sim.teleop.DriverPolicy.flowerFirstNoCount(preload);
        return teleop(TELEOP_FLOWER_PULL + "-" + seed, seed, o, p, false, preload, k);
    }
}
