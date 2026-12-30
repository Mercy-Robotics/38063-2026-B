package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.localization.HeadingCheck;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.world.Arena;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** Diagnosis only, never merged. */
public class DiagParkTmpTest {
    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Before
    public void lasers() {
        SimCalibration.wallLasers();
    }

    @Test
    public void liftUp() throws Exception {
        sweep(Scenarios.ParkFrom.LIFT_UP);
    }

    @Test
    public void farSpot() throws Exception {
        sweep(Scenarios.ParkFrom.FAR_SPOT);
    }

    @Test
    public void partnerEarly() throws Exception {
        partner(true);
    }

    @Test
    public void partnerLate() throws Exception {
        partner(false);
    }

    private static Object get(Object o, String name) {
        try {
            for (Class<?> c = o.getClass(); c != null; c = c.getSuperclass()) {
                try {
                    java.lang.reflect.Field f = c.getDeclaredField(name);
                    f.setAccessible(true);
                    return f.get(o);
                } catch (NoSuchFieldException e) {
                    // up
                }
            }
            return null;
        } catch (IllegalAccessException e) {
            throw new AssertionError(e);
        }
    }

    private static double deg(double r) {
        return Math.toDegrees(TeleOpRun.wrap(r));
    }

    private static void sweep(Scenarios.ParkFrom from) throws Exception {
        int parks = 0;
        int refusedN = 0;
        for (long seed = 5201; seed <= 5220; seed++) {
            TeleOpRun run = Scenarios.teleopEndgamePark(from, seed, 2, KineticPort.NONE);
            Object[] last = {null, null, null};
            boolean[] refused = {false};
            double[] t = {0, Double.NaN, Double.NaN, Double.NaN};
            String id = "DIAG " + from + " " + seed + " ";
            run.perLoop(() -> {
                ForcedPark fp = run.runner.robot.teleop().intent().forcedPark();
                ForcedPark.State st = fp.state();
                RobotState s = run.runner.robot.state();
                Object b = Assists.poseBlock(s);
                double left = run.leftS();
                refused[0] |= st == ForcedPark.State.UNAVAILABLE;
                Object loc = run.runner.robot.localization();
                HeadingCheck hc = (HeadingCheck) get(loc, "heading");
                double pinU = (Double) get(hc, "pinU");
                double imuU = (Double) get(hc, "imuU");
                if (Double.isNaN(t[1]) && left < 115.0 && left > 0) {
                    t[1] = pinU - run.heading();
                    t[2] = imuU - run.heading();
                }
                boolean change = st != last[0] || b != last[1] || s.loc.headingSource != last[2];
                boolean tick = left < t[0] && left > 0;
                if (left > 0 && left <= 60.0 && (change || tick)) {
                    last[0] = st;
                    last[1] = b;
                    last[2] = s.loc.headingSource;
                    t[0] = left - (left > 10.0 ? 4.0 : 0.5);
                    Object base = get(run.policy, "base");
                    Object tag = run.runner.robot.localization().localizer().tagOut();
                    System.out.println(String.format("%sL%.1f %s/%s xy(%.2f,%.2f) v%.2f h%.0f | err %.2fm fused%.1f pin%.1f imu%.1f seedDiff%.1f win%s seed%s %s trust %s sigH%.1f sigP%.3f fix%.1f | tag sent%s acc%s dem%s mode%s h%.1f | tPark %.2f forced@%.2f spot %d goal(%.2f,%.2f) cmd(%.2f,%.2f,%.2f) | drv %s %s held%d",
                            id, left, st, b, run.x(), run.y(), run.speed(), deg(run.heading()),
                            Math.hypot(s.xM - run.x(), s.yM - run.y()), deg(s.headingRad - run.heading()),
                            deg(pinU - run.heading() - t[1]), deg(imuU - run.heading() - t[2]),
                            Math.toDegrees(hc.out().seedDiffRad), hc.out().windowOver, hc.out().seedOver,
                            s.loc.headingSource, s.loc.trust, Math.toDegrees(s.loc.headingSigmaRad()),
                            s.loc.positionSigmaM(), Math.min(99, s.loc.fixAgeS),
                            get(tag, "sent"), get(tag, "accepted"), get(tag, "demoted"), get(tag, "mode"),
                            deg((Double) get(tag, "hRad") - run.heading()),
                            fp.tParkS(), fp.forcedStartS() - fp.teleEndS() + 120 > 0 ? fp.teleEndS() - fp.forcedStartS() : -1,
                            fp.spot(), fp.goalX(), fp.goalY(), fp.forward(), fp.left(), fp.turn(),
                            base == null ? "-" : get(base, "s"), base == null ? "-" : get(base, "atSpot"), run.held()));
                }
            });
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.playToEnd();
            boolean parked = run.balls.referee().parked;
            parks += parked ? 1 : 0;
            refusedN += !parked && refused[0] ? 1 : 0;
            System.out.println(id + "RESULT parked " + parked + " refused " + refused[0] + " at(" + String.format("%.2f,%.2f", run.x(), run.y()) + ")");
        }
        System.out.println("DIAG " + from + " TOTAL parked " + parks + " refused " + refusedN + " missed " + (20 - parks - refusedN));
    }

    private static void partner(boolean seenEarly) throws Exception {
        final DriverPolicy close = new DriverPolicy() {
            @Override
            public String name() {
                return "closeToTheZone";
            }

            @Override
            public void init(TeleOpRun run) {
            }

            @Override
            public void decide(TeleOpRun run) {
                double[] p = Scenarios.partnerSpot();
                run.driveTo(p[0] + 0.7, p[1], Math.PI, 0.5);
            }
        };
        int parks = 0;
        double worst = 0;
        String id = "DIAG PARTNER_" + (seenEarly ? "EARLY" : "LATE") + " ";
        for (long seed = 5201; seed <= 5220; seed++) {
            TeleOpRun run = Scenarios.teleopEndgamePark(Scenarios.ParkFrom.PARTNER_ON_SPOT, seed, 0, KineticPort.NONE);
            Arena arena = Arena.of(run.world);
            SimAgent partner = arena.agent(0);
            partner.brakeG = Scenarios.PARKED_BRAKE_G;
            double[] max = {0};
            run.perLoop(() -> {
                if (seenEarly && run.leftS() <= 15.0) {
                    run.override(close);
                }
                if (arena.touchingUs(partner)) {
                    max[0] = arena.partnerImpactMps;
                }
            });
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.playToEnd();
            boolean parked = run.balls.referee().parked;
            parks += parked ? 1 : 0;
            worst = Math.max(worst, max[0]);
            System.out.println(String.format("%s%d parked %s hit %.3f speed %.3f", id, seed, parked, max[0], run.speed()));
        }
        System.out.println(String.format("%sTOTAL parked %d hardest %.3f", id, parks, worst));
    }
}
