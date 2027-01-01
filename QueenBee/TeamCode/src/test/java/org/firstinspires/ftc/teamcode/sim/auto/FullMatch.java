package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.autonomy.TruthWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.world.Arena;

/** Scratch: AUTO on the whole robot loop with balls and contact physics, one robot. */
public final class FullMatch {
    static final boolean TRACE = Boolean.getBoolean("trace");

    public static void main(String[] a) {
        int choice = Integer.parseInt(a[0]);
        for (int i = 1; i < a.length; i++) {
            if (Boolean.getBoolean("full")) {
                full(Long.parseLong(a[i]), choice);
            } else {
                auto(Long.parseLong(a[i]), choice);
            }
        }
    }

    /** A no-show robot's 4 pre-loads: in the LOADING ZONE, against the wall. */
    static void noShow(BallWorld w, Alliance al, int n) {
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < n; k++) {
            double x = d / 2 + 0.001;
            double y = (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M) / 2 + (k - (n - 1) / 2.0) * (d + 0.002);
            if (al == Alliance.BLUE) {
                x = FieldConfig.FIELD_SIZE_M - x;
                y = FieldConfig.FIELD_SIZE_M - y;
            }
            w.spawn(Ball.POLLEN, Alliance.RED, x, y);
        }
    }

    static String loc(MatchRunner r) {
        org.firstinspires.ftc.teamcode.localization.PoseState p = r.robot.state().loc;
        return p.trust + String.format(" trusted %s suspect %s sig %.3f/%.3f fix %.1fs est (%.2f, %.2f, %.1f) ", r.robot.state().poseTrusted, p.headingSuspect, Math.sqrt(Math.max(p.pXX, p.pYY)), Math.sqrt(p.pHH), p.fixAgeS, p.xM, p.yM, Math.toDegrees(p.headingRad));
    }

    static String why(org.firstinspires.ftc.teamcode.shot.FireReasons f) {
        return f.first() + " sub " + (f.firstCode < 0 ? 0 : f.sub[f.firstCode]) + String.format(" p %.2f min %.2f conf %.2f qFix %.2f qPose %.2f ok %d", f.pMake, f.minP, f.confidence, f.qFix, f.qPose, f.loopsOk);
    }

    static org.firstinspires.ftc.teamcode.sim.view.SimRecorder rec;
    /** True: the old upper bound, with the sim's own ball list and HIVE state handed to the robot. */
    public static final boolean TRUTH = Boolean.getBoolean("truth");
    /** One robot on the field: nobody else claims a source. */
    static final org.firstinspires.ftc.teamcode.world.PartnerPreset SOLO = org.firstinspires.ftc.teamcode.world.PartnerPreset.P7_NO_SHOW;
    /** -Dpartner=none: the partner did not show, and its pre-loads lie in the LOADING ZONE. Else it stands as in the record. */
    static final boolean PARTNER = !"none".equals(System.getProperty("partner"));
    static final org.firstinspires.ftc.teamcode.world.PartnerPreset PRESET = PARTNER ? RecordPartner.PRESET : SOLO;
    static org.firstinspires.ftc.teamcode.world.WorldView seen;
    static boolean left;
    static final ShotLog SHOTS = new ShotLog();
    static boolean parked;
    static int autoG402;

    /** AUTO, the 8 s transition, and the self-driving TELEOP on one field. */
    static void full(long seed, int choice) {
        MatchRunner r = auto(seed, choice);
        BallWorld w = r.world.balls();
        int autoTips = w.hives().tipsBy(0);
        parked = org.firstinspires.ftc.teamcode.sim.ball.Referee.inOwnLoadingZone(w.robot(), Alliance.RED);
        AutoReferee end = new AutoReferee(0.0);
        end.end(r.world.chassis.xM, r.world.chassis.yM);
        left = end.left();
        r.phase(MatchInputs.Phase.STOPPED);
        r.loop();
        org.firstinspires.ftc.teamcode.sim.autonomy.AutonomySim.Run t = org.firstinspires.ftc.teamcode.sim.autonomy.FullTeleop.after(r, seed);
        if (rec != null) {
            rec.follow(t.run.runner);
            rec.setWorld(t.seen);
            rec.setPath(t.autonomy.nav().path());
            rec.setTask(() -> {
                org.firstinspires.ftc.teamcode.auto.exec.TaskExecution e = t.autonomy.executor();
                return t.autonomy.state() + " " + (e.current() == null ? "-" : e.current().kind + " " + e.current().targetId);
            });
            t.run.perLoop(rec::tick);
        }
        org.firstinspires.ftc.teamcode.sim.SenseMeter sense = new org.firstinspires.ftc.teamcode.sim.SenseMeter();
        t.run.perLoop(() -> {
            if (t.run.sinceStartS() > 0) {
                sense.tick(t.run.runner, t.seen);
            }
        });
        final String[] last = {""};
        final double[] said = {-9};
        t.run.perLoop(() -> {
            String now = w.controlled() + "/" + w.launcher().made + "/" + w.hives().tipsBy(0) + "/" + w.launcher().launches;
            if (!now.equals(last[0]) || t.run.sinceStartS() - said[0] > 3.0) {
                last[0] = now;
                said[0] = t.run.sinceStartS();
                org.firstinspires.ftc.teamcode.superstructure.SuperState u = t.run.sup();
                System.out.printf("  T%6.2f at (%.2f, %.2f, %.0f) est (%.2f, %.2f) ctl %d held %d made %d/%d tips %d up %d shovel %.0f %s auto %s pts %d zero %s turret %.0f %s%n", t.run.sinceStartS(), t.run.x(), t.run.y(),
                        Math.toDegrees(t.run.heading()), t.run.runner.robot.state().xM, t.run.runner.robot.state().yM, w.controlled(), u.heldCount, w.launcher().made, w.launcher().launches, w.hives().tipsBy(0),
                        w.hives().upCellCount(0, r.world.nowNs()), r.world.shovelAlphaDeg(), u.goal, t.autonomy.state(), w.referee().points(), u.turretZeroValid, Math.toDegrees(r.world.turretRad()), u.aim + " " + why(t.run.runner.robot.state().fire));
            }
        });
        final int[] n = {w.launcher().launches, 0, 0, 0, 0};
        final java.util.TreeMap<String, Integer> why = new java.util.TreeMap<>();
        final double[] top = {0, 0};
        final double[] lag = {0};
        t.run.perLoop(() -> {
            org.firstinspires.ftc.teamcode.sim.SimChassis c = r.world.chassis;
            top[0] = Math.max(top[0], r.world.liftM());
            org.firstinspires.ftc.teamcode.RobotState q = t.run.runner.robot.state();
            if (Math.hypot(c.vxMps, c.vyMps) > 0.1 && q.sup.heldCount > 0 && q.sup.goal == org.firstinspires.ftc.teamcode.superstructure.Goal.SCORE) {
                if (q.fire.first() == org.firstinspires.ftc.teamcode.shot.FireReason.TURRET_OFF_TARGET && r.world.nowNs() * 1e-9 - lag[0] > 1.0) {
                    lag[0] = r.world.nowNs() * 1e-9;
                    System.out.printf("   OFF want %.0f face %.0f is %.0f deg, rate %.0f, robot %.0f deg/s, %.2f m/s, feasible %s%n", Math.toDegrees(q.shot.turretRad), Math.toDegrees(q.shot.trackRad), Math.toDegrees(r.world.turretRad()), Math.toDegrees(q.shot.turretRateRadPerS), Math.toDegrees(c.omegaRadPerS), Math.hypot(c.vxMps, c.vyMps), q.shot.feasible);
                }
                why.merge(q.fire.permit ? "PERMIT " + q.sup.aim : String.valueOf(q.fire.first()), 1, Integer::sum);
            }
            if (q.sup.lift == org.firstinspires.ftc.teamcode.superstructure.SuperState.Lift.MOVING && r.world.nowNs() * 1e-9 - top[1] > 0.5) {
                top[1] = r.world.nowNs() * 1e-9;
                System.out.printf("   LIFT %.3f m, state %.3f, turret %.0f hood %.0f aim %s%n", r.world.liftM(), q.sup.liftM, Math.toDegrees(r.world.turretRad()), Math.toDegrees(q.sup.hoodRad), q.sup.aim);
            }
            if (w.launcher().launches != n[0]) {
                n[0] = w.launcher().launches;
                n[1] += r.world.liftM() > 0.075 ? 1 : 0;
                n[2] += Math.hypot(c.vxMps, c.vyMps) > 0.1 ? 1 : 0;
            }
            double want = Math.atan2((r.world.hives().audUpAt(0, r.world.nowNs()) ? 1.4 : 2.2) - c.yM, FieldConfig.HIVE_RED_CENTER_X_M - c.xM) - c.headingRad - Math.PI;
            n[3]++;
            n[4] += Math.abs(Math.toDegrees(Math.IEEEremainder(want - r.world.turretRad(), 2 * Math.PI))) < 15 ? 1 : 0;
        });
        TimeBudget budget = new TimeBudget();
        t.run.perLoop(() -> budget.tick(t.run.runner, t.autonomy, t.seen, t.run.sinceStartS()));
        t.run.perLoop(() -> SHOTS.tick(r.world, t.run.runner.robot.state()));
        t.run.perLoop(() -> fouls(r.world, w, "TELEOP", t.run.sinceStartS()));
        t.run.init(7.9);
        System.out.println("AUTO TIPs settled in the transition (10.5.B): " + (w.hives().tipsBy(0) - autoTips));
        t.run.start();
        t.run.playToEnd(); SHOTS.end();
        org.firstinspires.ftc.teamcode.sim.ball.Referee f = w.referee();
        StringBuilder b = new StringBuilder();
        for (org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule x : org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.values()) {
            if (f.fouls(x) > 0) {
                b.append(x).append(" x").append(f.fouls(x)).append(' ');
            }
        }
        int total = f.points() + (left ? 3 : 0) + (parked ? 5 : 0);
        sense.print("TELEOP");
        budget.print(w.hives().tipsBy(0) - autoTips);
        System.out.println("MOVING " + why + " lift top " + top[0]);
        System.out.printf("FULL seed %d choice %d: %d points = %d TIPs (%d in AUTO), %d in the up CELL, GARDEN %d, LEAVE %s, AUTO PARK %s, PARK %s | made %d/%d | TELEOP shots lift up %d, moving %d, turret on HIVE %d%% | fouls %s%n", seed, choice, total, f.tips, autoTips,
                f.cellBalls, f.gardenBalls, left, parked, f.parked, w.launcher().made, w.launcher().launches, n[1], n[2], 100 * n[4] / n[3], b.length() == 0 ? "none" : b);
        // G402 is one MAJOR FOUL a match
        System.out.println("NET " + (total - f.penalty() - (autoG402 > 0 ? 20 : 0))
                + (f.yellowCard() ? " YELLOW CARD" : ""));
        if (rec != null) {
            try {
                rec.write(new java.io.File(System.getProperty("rec")));
            } catch (java.io.IOException e) {
                throw new RuntimeException(e);
            }
        }
    }

    private static final int[] FOULS = new int[org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.values().length];

    /** Every new foul with the robot's true pose. */
    private static void fouls(SimWorld world, BallWorld w, String when, double tS) {
        for (org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule x : org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.values()) {
            int n = w.referee().fouls(x);
            if (n != FOULS[x.ordinal()]) {
                FOULS[x.ordinal()] = n;
                org.firstinspires.ftc.teamcode.sim.SimChassis c = world.chassis;
                System.out.printf("FOUL %s %s %.2f at (%.3f, %.3f, %.0f) v (%.2f, %.2f) controlled %d%n", x, when, tS, c.xM, c.yM, Math.toDegrees(c.headingRad), c.vxMps, c.vyMps, w.controlled());
            }
        }
    }

    static MatchRunner auto(long seed, int choice) {
        SimCalibration.apply();
        SimCalibration.shovel();
        TruthWorld truth = new TruthWorld();
        org.firstinspires.ftc.teamcode.perception.CameraModel camera = org.firstinspires.ftc.teamcode.perception.CameraModel.fromConfig();
        org.firstinspires.ftc.teamcode.world.WorldStep world = TRUTH ? truth : new org.firstinspires.ftc.teamcode.world.WorldModel(null, camera, PRESET);
        ((org.firstinspires.ftc.teamcode.world.WorldTable) truth.view()).partnerPreset = PRESET;
        RobotHooks hooks = AutoWiring.hooks(null, KineticPort.NONE, new RobotHooks(), world);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        SimWorld.Options o = Scenarios.teleopOptions(seed);
        o.start(PlanField.START_X, PlanField.START_Y, PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, KineticPort.NONE, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);
        if (TRUTH) {
            r.robot.localization().hives().assume(TagMap.HIVE_RED, o.redHiveAudUp);
            r.robot.localization().hives().assume(TagMap.HIVE_BLUE, o.blueHiveAudUp);
        } else {
            org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam.on(r.world, camera, null);
        }
        seen = world.view();
        r.world.placeTurretAtZeroStop();
        BallWorld w = r.world.balls();
        FieldBalls.matchStart(w, 4);
        if (!PARTNER) {
            noShow(w, Alliance.RED, 4);
        }
        noShow(w, Alliance.BLUE, 8);
        truth.bind(r.world, Alliance.RED, o.redHiveAudUp);
        Arena arena = Arena.attach(r.world);
        RecordPartner partner = PARTNER ? RecordPartner.add(arena) : null;
        src.setChoice(choice);
        for (int i = 0; i < 300; i++) { r.loop();  }
        System.out.println("INIT end: " + loc(r) + why(r.robot.state().fire));
        r.phase(MatchInputs.Phase.RUNNING);
        arena.matchStartS = r.world.nowS();
        LegClock legs = new LegClock();
        IdleLog idle = new IdleLog();
        rec = System.getProperty("rec") != null ? new org.firstinspires.ftc.teamcode.sim.view.SimRecorder(r, "full-match") : null;
        org.firstinspires.ftc.teamcode.sim.SenseMeter sense = new org.firstinspires.ftc.teamcode.sim.SenseMeter();
        if (rec != null) {
            rec.setWorld(seen);
            rec.setTask(() -> {
                org.firstinspires.ftc.teamcode.auto.exec.TaskExecution e = src.executor();
                return "AUTO " + (e.current() == null ? "-" : e.current().kind + " " + e.current().targetId);
            });
        }
        int tasks = -1;
        int tips = 0;
        int made = 0;
        int ctl = -1;
        String was = "";
        org.firstinspires.ftc.teamcode.auto.exec.TaskExecution.Status st = null;
        while (src.matchTimeS() < (Boolean.getBoolean("full") ? 30.0 : 32.0) && r.loopCount() < 20000) {
            r.loop();
            fouls(r.world, w, "AUTO", src.matchTimeS());
            SHOTS.tick(r.world, r.robot.state());
            idle.tick(r.world, r.robot.state(), src);
            legs.tick(src, (org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep) hooks.drive, r.world, r.robot.state());
            sense.tick(r, seen);
            if (rec != null) {
                rec.tick();
            }
            truth.bind(r.world, Alliance.RED, r.world.hives().audUpAt(0, r.world.nowNs()));
            if (TRACE && r.loopCount() % 5 == 0 && src.matchTimeS() < 7) {
                org.firstinspires.ftc.teamcode.superstructure.SuperState u = r.robot.state().sup;
                StringBuilder b = new StringBuilder();
                for (int g = 0; g < u.refusal.length; g++) {
                    if (u.refusal[g] != null && u.refusal[g].ordinal() != 0) b.append(org.firstinspires.ftc.teamcode.superstructure.Goal.values()[g]).append(':').append(u.refusal[g]).append(' ');
                }
                System.out.printf("   t%.2f ph %d asked %s hold %s goal %s fire %s aim %s shovel %s staged %s ref %s ok %d %s p %.2f dist %.3f%n", src.matchTimeS(), src.executor().phase(), r.robot.state().requests.fireAsked, r.robot.state().requests.holdFire, u.goal, u.fire, u.aim, u.shovel + "/" + u.shovelPose, u.ballStaged, b, r.robot.state().fire.loopsOk, r.robot.state().fire.first(), r.robot.state().fire.pMake, src.executor().distanceToGoal());
            }
            boolean say = src.tasksStarted() != tasks || w.hives().tipsBy(0) != tips || w.launcher().made != made || w.controlled() != ctl;
            tasks = src.tasksStarted();
            tips = w.hives().tipsBy(0);
            made = w.launcher().made;
            ctl = w.controlled();
            if (src.executor().status() != st) {
                st = src.executor().status();
                System.out.printf("%5.2f DV %s held %d pocket %s%n", src.matchTimeS(), st, r.robot.state().sup.heldCount, r.robot.state().sup.pocketRight);
            }
            if (Boolean.getBoolean("vtrace") && r.loopCount() % 3 == 0 && src.executor().current() != null) { org.firstinspires.ftc.teamcode.superstructure.SuperState u = r.robot.state().sup; org.firstinspires.ftc.teamcode.sim.SimChassis c = r.world.chassis; double ch = Math.cos(c.headingRad), sh = Math.sin(c.headingRad); System.out.printf("   VT %.2f %s:%d ph%d x %.3f y %.3f h %.0f f %.2f l %.2f held %d %s %s %s left %.2f%n", src.matchTimeS(), src.executor().current().kind, src.executor().current().targetId, src.executor().phase(), c.xM, c.yM, Math.toDegrees(c.headingRad), c.vxMps * ch + c.vyMps * sh, -c.vxMps * sh + c.vyMps * ch, u.heldCount, u.shovel, u.aim, u.fire, src.executor().distanceToGoal()); }
            if (Boolean.getBoolean("spill") && src.executor().current() != null && src.executor().current().targetId == 4 && r.loopCount() % 3 == 0) try { StringBuilder pb = new StringBuilder(); for (int k = 0; k < w.size(); k++) { org.firstinspires.ftc.teamcode.sim.ball.Ball b = w.ball(k); String t = b.piece == 0 ? "P" : b.color == Alliance.RED ? "N" : "B"; if (b.where == org.firstinspires.ftc.teamcode.sim.ball.Ball.Where.FLOOR && b.x < 2.2 && b.y < 0.6) pb.append(String.format(" %s(%.2f,%.2f)", t, b.x, b.y)); if (b.where == org.firstinspires.ftc.teamcode.sim.ball.Ball.Where.PATH) pb.append(String.format(" %s@%.2f", t, b.s)); } java.lang.reflect.Field ff = org.firstinspires.ftc.teamcode.auto.exec.TaskExecutor.class.getDeclaredField("snap"); ff.setAccessible(true); org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot q = (org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot) ff.get(src.executor()); pb.append(" | sees"); for (int k = 0; k < q.ballCount; k++) if (q.ballX[k] < 2.2 && q.ballY[k] < 0.6) pb.append(String.format(" %d(%.2f,%.2f)%.1f", q.ballKind[k], q.ballX[k], q.ballY[k], q.ballConf[k])); org.firstinspires.ftc.teamcode.superstructure.SuperState u = r.robot.state().sup; System.out.printf("   SP %.2f ph %d held %d ctl %d (%.2f,%.2f,%.0f)%s%n", src.matchTimeS(), src.executor().phase(), u.heldCount, w.controlled(), r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), pb); } catch (Exception e) { throw new RuntimeException(e); }
            if (Boolean.getBoolean("ptrace") && r.loopCount() % 25 == 0) {
                org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep ds = (org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep) hooks.drive;
                org.firstinspires.ftc.teamcode.superstructure.SuperState u = r.robot.state().sup;
                System.out.printf("   DT %.2f (%.2f, %.2f, %.0f) v %.2f dist %.2f fall %s avoid %.2f shovel %s/%s next %s feas %s up %s mid %s goal %s aim %s ref %s%n", src.matchTimeS(), r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), Math.hypot(r.world.chassis.vxMps, r.world.chassis.vyMps),
                        src.executor().distanceToGoal(), ds.fallHolding(), ds.avoid().scale, u.shovel, u.shovelPose, r.robot.state().shot.nextCell, r.robot.state().shot.feasible, seen.ourUpIsAudience(), seen.midTip(), u.goal, u.aim, java.util.Arrays.toString(u.refusal));
                StringBuilder rb = new StringBuilder();
                for (int k = 0; k < seen.robotCount(); k++) rb.append(String.format(" %s(%.2f,%.2f r%.2f v%.2f still %.1f)", seen.robotKind(k), seen.robotXM(k), seen.robotYM(k), seen.robotRadiusM(k), Math.hypot(seen.robotVxMps(k), seen.robotVyMps(k)), seen.robotStationaryS(k)));
                if (arena.agentCount() > 0) System.out.printf("   RB %.2f real (%.2f, %.2f, %.2f)%s%n", src.matchTimeS(), arena.agent(0).xM, arena.agent(0).yM, arena.agent(0).headingRad, rb);
            }
            String now = r.robot.state().sup.shovel + " dock " + ((org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep) hooks.drive).dock().state() + " task " + src.executor().current().kind + " ph " + src.executor().phase();
            if (Boolean.getBoolean("strace") && now.contains("dock APPROACH") && r.loopCount() % 3 == 0) {
                System.out.printf("   AP %.2f (%.3f, %.3f) v %.2f%n", src.matchTimeS(), r.world.chassis.xM, r.world.chassis.yM, Math.hypot(r.world.chassis.vxMps, r.world.chassis.vyMps));
            }
            if (Boolean.getBoolean("strace") && !now.equals(was)) {
                was = now;
                System.out.printf("   ST %.2f %s (%.2f, %.2f, %.0f) v %.2f held %d ctl %d alpha %.0f%n", src.matchTimeS(), now, r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), Math.hypot(r.world.chassis.vxMps, r.world.chassis.vyMps), r.robot.state().sup.heldCount, w.controlled(), r.world.shovelAlphaDeg());
            }
            if (say) {
                System.out.printf("%5.2f task %d %s:" + src.executor().current().targetId + " h" + r.robot.state().sup.heldCount + " ph" + src.executor().phase() + " | at (%.2f, %.2f, %.0f) ctl %d made %d tips %d up %d shovel %s flower %d/%d%n", src.matchTimeS(), tasks,
                        (src.executor().current() == null ? "-" : src.executor().current().kind), r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), ctl, made, tips,
                        w.hives().upCellCount(0, r.world.nowNs()), String.format("%.0f", r.world.shovelAlphaDeg()), w.drain().pollen[0], w.drain().pollen[1]);
                org.firstinspires.ftc.teamcode.superstructure.SuperState u = r.robot.state().sup;
                System.out.printf("        held %d known %s zero %s aim %s fire %s gate %s lift %s why %s%n", u.heldCount, u.countKnown, u.turretZeroValid, u.aim, u.fire, u.gate, u.lift, loc(r) + why(r.robot.state().fire));
            }
        }
        idle.end();
        sense.print("AUTO");
        legs.print(src.choiceScript());
        autoG402 = legs.ref.g402();
        System.out.printf("AUTO fouls: G409 %d (waited %.2f s in %d holds), G407 %d (most controlled %d), G402 %d, G417 %d%n", legs.ref.g409(), legs.fallWaitS, legs.fallHolds,
                w.referee().fouls(org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.G407), w.referee().maxControlled, legs.ref.g402(), w.referee().fouls(org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.G417));
        System.out.println(partner == null ? "PARTNER none: its pre-loads lie in the LOADING ZONE" : partner.report());
        System.out.printf("SEED %d choice %d (%s): tips %d launched %d made %d%n", seed, choice, src.choiceTitle(), tips, w.launcher().launches, made);
        return r;
    }
}
