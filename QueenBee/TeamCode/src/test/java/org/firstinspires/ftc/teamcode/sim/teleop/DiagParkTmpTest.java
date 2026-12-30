package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** Diagnosis only, never merged: why a forced park with two balls aboard fails, per seed. */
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

    private static void sweep(Scenarios.ParkFrom from) throws Exception {
        int parks = 0;
        for (long seed = 5201; seed <= 5220; seed++) {
            TeleOpRun run = Scenarios.teleopEndgamePark(from, seed, 2, KineticPort.NONE);
            StringBuilder tr = new StringBuilder();
            Object[] last = {null, null};
            run.perLoop(() -> {
                Object st = run.runner.robot.teleop().intent().forcedPark().state();
                RobotState s = run.runner.robot.state();
                Object b = Assists.poseBlock(s);
                if (st != last[0] || b != last[1] && run.leftS() < 20.0) {
                    last[0] = st;
                    last[1] = b;
                    tr.append(String.format(" %s/%s@%.1f(%.2f,%.2f v%.2f err%.2fm %.1fdeg)", st, b, run.leftS(), run.x(),
                            run.y(), run.speed(), Math.hypot(s.xM - run.x(), s.yM - run.y()),
                            Math.toDegrees(TeleOpRun.wrap(s.headingRad - run.heading()))));
                }
            });
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            run.playToEnd();
            boolean parked = run.balls.referee().parked;
            parks += parked ? 1 : 0;
            System.out.println("DIAG " + from + " " + seed + " parked " + parked + tr);
        }
        System.out.println("DIAG " + from + " TOTAL " + parks + " of 20");
    }
}
