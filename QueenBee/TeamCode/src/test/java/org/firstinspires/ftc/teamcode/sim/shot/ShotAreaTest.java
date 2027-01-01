package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.autonomy.ShotArea;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.junit.Test;

/** The planner's scoring sector is the solver's: every spot in it that the robot fits on is a shot the gate takes. */
public class ShotAreaTest {
    @Test
    public void everySpotTheRobotFitsOnIsAShotAtAnyHeading() {
        ShotArea area = new ShotArea();
        int checked = 0;
        int wide = 0;
        for (boolean aud : new boolean[] {true, false}) {
            for (BallType piece : new BallType[] {BallType.POLLEN, BallType.OWN_NECTAR}) {
                ShotParams p = ShotParams.defaults();
                ShotMapDump.Solver s = new ShotMapDump.Solver(p, aud, piece, false);
                ShotMapDump.Solver probe = s;
                probe.fill(0, 0, 0);
                area.aim(probe.in.target.aim.x, probe.in.target.aim.y);
                for (int i = 0; i < ShotArea.COUNT; i++) {
                    double x = area.x(i);
                    double y = area.y(i);
                    if (!ShotArea.fits(x, y)) {
                        continue;
                    }
                    for (int turn = 0; turn < 4; turn++) {
                        ShotSolution o = s.solve(x, y, turn * 0.5 * Math.PI);
                        assertTrue("(" + x + ", " + y + ") turned " + turn + ": " + o.noShotBits + " p " + o.pMake,
                                o.feasible && o.pMake >= 0.75);
                    }
                    checked++;
                    wide += Math.abs(area.bearingRad(i)) > Math.toRadians(45) ? 1 : 0;
                }
            }
        }
        assertTrue("spots " + checked + ", past 45 deg " + wide, checked > 200 && wide > 20);
    }
}
