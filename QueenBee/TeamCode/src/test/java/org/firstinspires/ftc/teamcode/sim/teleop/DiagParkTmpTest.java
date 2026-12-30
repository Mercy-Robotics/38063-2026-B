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

    @Test
    public void beside() throws Exception {
        sweep(null);
    }

    @Test
    public void presets() throws Exception {
        for (long seed = 5201; seed <= 5205; seed++) {
            TeleOpRun run = Scenarios.teleopManual(seed, KineticPort.NONE);
            report("PRESET", run);
        }
    }

    @Test
    public void ignored() throws Exception {
        for (int i = 0; i < TeleOpMatchSimTest.SEEDS; i++) {
            report("AUTOSCORE", Scenarios.teleopAutoScoreSolo(TeleOpMatchSimTest.SEED0 + i, KineticPort.NONE));
        }
        for (int i = 0; i < TeleOpMatchSimTest.SEEDS; i++) {
            report("MANUAL", Scenarios.teleopManual(TeleOpMatchSimTest.SEED0 + 100 + i, KineticPort.NONE));
        }
    }

    private static void report(String what, TeleOpRun run) throws Exception {
        TeleOpMatchSimTest.playMatch(run);
        StringBuilder f = new StringBuilder();
        for (org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule r
                : org.firstinspires.ftc.teamcode.sim.ball.Referee.Rule.values()) {
            int n = run.balls.referee().fouls(r);
            if (n > 0) {
                f.append(' ').append(r).append('=').append(n);
            }
        }
        System.out.println("DIAG " + what + " " + run.seed + " fired " + run.balls.launcher().launches + " made "
                + run.balls.launcher().made + " fouls" + f);
    }

    /** A real driver can stop beside the HIVE: there from 1:00, lift up from 0:30, pushing from 0:15. */
    private static final DriverPolicy BESIDE = new DriverPolicy() {
        @Override
        public String name() {
            return "besideHive";
        }

        @Override
        public void init(TeleOpRun run) {
        }

        @Override
        public void decide(TeleOpRun run) {
            if (run.leftS() > 30.0) {
                run.driver.releaseAll();
                run.driveOnto(2.59, 0.88, Math.PI, 0.7);
                return;
            }
            run.driver.hold("LIFT_UP");
            if (run.leftS() <= 15.0) {
                run.driver.hold("COLLECT");
                run.driver.sticks(0.8, 0.3, 0.2);
            } else {
                run.driver.sticks(0.0, 0.0, 0.0);
            }
        }
    };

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
            TeleOpRun run = Scenarios.teleopEndgamePark(from == null ? Scenarios.ParkFrom.LIFT_UP : from, seed, 2,
                    KineticPort.NONE);
            if (from == null) {
                run.perLoop(() -> {
                    if (run.leftS() <= 60.0) {
                        run.override(BESIDE);
                    }
                });
            }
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
                            id, left, st, b, run.x(), run.y(), run.speed(), Math.toDegrees(run.heading()),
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
