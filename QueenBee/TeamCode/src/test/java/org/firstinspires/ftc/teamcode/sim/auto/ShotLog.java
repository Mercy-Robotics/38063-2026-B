package org.firstinspires.ftc.teamcode.sim.auto;

import java.util.Map;
import java.util.TreeMap;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/** One line per launch: when, where it was aimed, and what each loop since the last launch waited for. Read only. */
final class ShotLog {
    private final Map<String, Double> waits = new TreeMap<>();
    private static final boolean TRACE = Boolean.getBoolean("waits");
    private final Map<String, double[]> track = new TreeMap<>();
    private int launches;
    /** Launched at a HIVE already moving, and into a CELL whose balls plus those in the air already tip it. */
    private int wastedTipping;
    private int wastedFull;
    private int loadedThirds;
    private final int[] inCell = new int[3];
    private double lastS;
    private double offS;

    void tick(SimWorld w, RobotState q) {
        double t = w.nowNs() * 1e-9;
        double dt = Math.min(0.1, t - lastS);
        lastS = t;
        SuperState u = q.sup;
        if (u.goal == Goal.SCORE && u.heldCount > 0) {
            String k;
            if (u.fire != SuperState.Fire.IDLE) {
                k = u.fire.name();
            } else if (!u.ballStaged) {
                k = "STAGE";
            } else if (u.aim != SuperState.Aim.READY) {
                boolean wheel = Math.abs(q.shot.wheelRadPerS - w.flywheelMainRadPerS()) > 0.02 * q.shot.wheelRadPerS;
                boolean hood = Math.abs(u.hoodRad - q.shot.hoodRad) > Math.toRadians(1);
                k = "AIM" + (wheel ? "-wheel" : "") + (hood ? "-hood" : "")
                        + (u.lift == SuperState.Lift.MOVING ? "-lift" : "") + (wheel || hood ? "" : Math.abs(u.hoodRad - q.shot.hoodRad) > Math.toRadians(0.9) ? "-hood1" : "-turret/hold");
                if (TRACE && launches > 0) {
                    System.out.printf("   WAIT %.3f %s turret %.2f want %.2f rate %.1f hood %.2f want %.2f wheel %.1f want %.1f feas %s lat %s%n", t, k, Math.toDegrees(w.turretRad()),
                            Math.toDegrees(q.shot.turretRad), Math.toDegrees(q.shot.turretRateRadPerS), Math.toDegrees(u.hoodRad), Math.toDegrees(q.shot.hoodRad),
                            w.flywheelMainRadPerS(), q.shot.wheelRadPerS, q.shot.feasible, q.shot.piece);
                }
            } else {
                k = q.fire.permit ? "CLAMP" : String.valueOf(q.fire.first());
            }
            waits.merge(k, dt, Double::sum);
        }
        double want = Math.atan2((w.hives().audUpAt(FullMatch.HIVE, w.nowNs()) ? 1.4 : 2.2) - w.chassis.yM,
                org.firstinspires.ftc.teamcode.config.generated.FieldConfig.HIVE_RED_CENTER_X_M + (FullMatch.HIVE == 0 ? 0.0
                : org.firstinspires.ftc.teamcode.config.generated.FieldConfig.HIVE_BLUE_CENTER_X_M - org.firstinspires.ftc.teamcode.config.generated.FieldConfig.HIVE_RED_CENTER_X_M) - w.chassis.xM) - w.chassis.headingRad - Math.PI;
        double[] k2 = track.computeIfAbsent(u.goal + "/" + u.aim, z -> new double[2]);
        k2[1] += dt;
        k2[0] += Math.abs(Math.toDegrees(Math.IEEEremainder(want - w.turretRad(), 2 * Math.PI))) < 15 ? 0 : dt;
        if (TRACE && t - offS > 0.4 && Math.abs(Math.toDegrees(Math.IEEEremainder(want - w.turretRad(), 2 * Math.PI))) >= 15) {
            offS = t;
            System.out.printf("   OFF %.2f %s/%s turret %.0f face %.0f track %.0f sol %.0f w %.0f zero %s lift %.2f robot %.0f at %.2f %.2f%n", t, u.goal, u.aim, Math.toDegrees(w.turretRad()), Math.toDegrees(want),
                    Math.toDegrees(q.shot.trackRad), Math.toDegrees(q.shot.turretRad), Math.toDegrees(q.omegaRadPerS), u.turretZeroValid, w.liftM(), Math.toDegrees(w.chassis.headingRad), w.chassis.xM, w.chassis.yM);
        }
        int n = w.balls().launcher().launches;
        if (n != launches) {
            launches = n;
            boolean tipping = w.hives().movingAt(FullMatch.HIVE, w.nowNs());
            boolean full = !tipping && loadedThirds >= 24;
            // a CELL that stood still with 24 for this long may have needed one more: counted apart, never left out
            boolean late = full && t - launchS >= 2.5;
            wastedLate += late ? 1 : 0;
            launchS = t;
            wastedTipping += tipping ? 1 : 0;
            wastedFull += full ? 1 : 0;
            if (tipping || full) {
                System.out.printf("WASTED %.3f n %d %s, %d thirds before it%s%n", t, n, tipping ? "HIVE moving" : "CELL full", loadedThirds, late ? ", 2.5 s or more after the last shot" : "");
            }
            StringBuilder b = new StringBuilder();
            waits.forEach((k, v) -> b.append(k).append('=').append(Math.round(v * 1000)).append(' '));
            waits.clear();
            System.out.printf("SHOT %.3f n %d %s lift %.3f v %.2f bearing %.2f hood %.2f theta %.2f wheel %.1f p %.2f cross %.3f %.3f %.3f | %s%n",
                    t, n, u.firedPiece, w.liftM(), Math.hypot(w.chassis.vxMps, w.chassis.vyMps),
                    Math.toDegrees(Math.IEEEremainder(w.chassis.headingRad + w.turretRad() + Math.PI, 2 * Math.PI)),
                    Math.toDegrees(u.hoodRad), Math.toDegrees(q.shot.thetaGRad), q.shot.wheelRadPerS, q.shot.pMake,
                    w.balls().launcher().result.crossX, w.balls().launcher().result.crossY, w.balls().launcher().result.crossZ, b + String.format("px=%.0f py=%.0f wheelAt=%.0f", 1000 * w.chassis.xM, 1000 * w.chassis.yM, 1000 * (w.balls().launcher().lastWheelBefore / q.shot.wheelRadPerS - 1)));
        }
        loadedThirds = loaded(w, inCell);
    }

    /** The up CELL's balls plus those in the air, in thirds of a POLLEN. A ball that will miss counts too. */
    private static int loaded(SimWorld w, int[] in) {
        w.hives().cellContents(FullMatch.HIVE, w.hives().audUpAt(FullMatch.HIVE, w.nowNs()), w.nowNs(), in);
        int sum = 3 * in[0] + 5 * (in[1] + in[2]);
        for (int i = 0; i < w.balls().size(); i++) {
            Ball b = w.balls().ball(i);
            if (b.where == Ball.Where.FLIGHT && b.shot) { // not the balls that fall out of a tipping CELL
                sum += b.piece == Ball.POLLEN ? 3 : 5;
            }
        }
        return sum;
    }

    private double launchS = Double.NEGATIVE_INFINITY;
    private int wastedLate;

    void end() {
        System.out.printf("WASTE %d of %d: HIVE moving %d, CELL full %d (of these, %d were 2.5 s or more after the last shot, at a CELL that stood still)%n", wastedTipping + wastedFull, launches, wastedTipping, wastedFull, wastedLate);
        track.forEach((k, v) -> System.out.printf("OFFHIVE %s %.1f of %.1f s%n", k, v[0], v[1]));
    }
}
