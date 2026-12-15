package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The field-frame vector method (SHOT-PHYSICS.md 9.2, 9.3; M4-PLAN.md 1.1): 200 cases (range 1.0 to 3.5 m, launcher
 * speed 0 to 1.5 m/s in 8 directions, yaw -90 to +90 deg/s) solved with {@code u_s = u_g - v_L} and flown by the check
 * (run B: the full flight model with the launcher's velocity added, the mechanisms at the command) cross the CELL plane
 * within 10 mm of the aim point.
 */
public class MovingShotGalileanTest {
    static final double DEG = Math.PI / 180.0;
    static final int CASES = 200;

    /** A deterministic case table: range, approach, heading, speed, direction, yaw rate. */
    static double[] testCase(int i) {
        double range = 1.0 + 2.5 * ((i * 37) % CASES) / (CASES - 1.0);
        double approach = (-30.0 + 60.0 * ((i * 53) % 17) / 16.0) * DEG;
        double heading = (i * 41 % 360) * DEG;
        double speed = 1.5 * (i % 7) / 6.0;
        double dir = (i % 8) * 45.0 * DEG;
        double yaw = (-90.0 + 180.0 * ((i * 29) % 11) / 10.0) * DEG;
        return new double[]{range, approach, heading, speed, dir, yaw};
    }

    @Test
    public void twoHundredCasesCrossWithinTenMillimeters() {
        int feasible = 0;
        int fastFeasible = 0;
        double worst = 0.0;
        StringBuilder bad = new StringBuilder();
        for (int i = 0; i < CASES; i++) {
            double[] c = testCase(i);
            MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(c[0], c[1], c[2])
                    .moving(c[3] * Math.cos(c[4]), c[3] * Math.sin(c[4]), c[5]);
            ShotSolution s = r.settleLoops(3);
            if (!s.feasible) {
                continue;
            }
            feasible++;
            if (c[3] >= 1.0 && Math.abs(c[5]) >= 60 * DEG) {
                fastFeasible++;
            }
            worst = Math.max(worst, s.missM);
            if (!(s.missM < 0.010)) {
                bad.append(String.format("%n case %d R %.2f v %.2f yaw %.0f miss %.1f mm", i, c[0], c[3], c[5] / DEG,
                        1000 * s.missM));
            }
        }
        assertTrue("feasible " + feasible, feasible >= CASES * 3 / 4);
        assertTrue("fast and turning cases solved: " + fastFeasible, fastFeasible >= 10);
        assertTrue("worst " + worst + bad, bad.length() == 0);
    }
}
