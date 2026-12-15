package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.junit.Test;

/**
 * Determinism (TEST-PLAN.md 4.8; M4-PLAN.md 1.1): two solvers fed the same 500 scripted loops (driving, turning, a
 * piece change, a pose jump, the feed window) give bit-identical solutions, nudges, and arcs.
 */
public class ShotDeterminismTest {
    private static final int LOOPS = 500;

    /** Advances the scripted inputs to loop {@code i} (the same for both rigs). */
    static void script(MovingShotSolverTest.Rig r, int i) {
        double s = i * 0.02;
        r.in.vxMps = 0.3 * StrictMath.sin(0.7 * s);
        r.in.vyMps = 0.2 * StrictMath.cos(0.5 * s);
        r.in.omegaRadPerS = 0.6 * StrictMath.sin(0.3 * s);
        r.in.xM += r.in.vxMps * 0.02;
        r.in.yM += r.in.vyMps * 0.02;
        r.in.thetaRad += r.in.omegaRadPerS * 0.02;
        if (i == 200) {
            r.in.xM += 0.2; // a vision jump: a cold start
        }
        if (i == 300) {
            r.healthy(BallType.UNKNOWN);
        }
        if (i == 400) {
            r.healthy(BallType.OWN_NECTAR);
        }
        r.solver.setFeedWindow(i % 50 >= 40);
    }

    @Test
    public void fiveHundredLoopsBitIdentical() throws IllegalAccessException {
        MovingShotSolverTest.Rig a = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.4);
        MovingShotSolverTest.Rig b = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.4);
        for (int i = 0; i < LOOPS; i++) {
            script(a, i);
            script(b, i);
            a.loop();
            b.loop();
            assertSame(a.sol, b.sol, i);
            assertEquals(Double.doubleToRawLongBits(a.solver.nudgeV(MovingShotSolver.SLOT_POLLEN)),
                    Double.doubleToRawLongBits(b.solver.nudgeV(MovingShotSolver.SLOT_POLLEN)));
            for (int k = 0; k < a.solver.arc.xyz.length; k++) {
                assertEquals(Float.floatToRawIntBits(a.solver.arc.xyz[k]), Float.floatToRawIntBits(b.solver.arc.xyz[k]));
            }
            a.settle();
            b.settle();
        }
    }

    /** Every primitive field of two solutions bit-identical (the logged fields included). */
    static void assertSame(ShotSolution x, ShotSolution y, int loop) throws IllegalAccessException {
        for (Field f : ShotSolution.class.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers())) {
                continue;
            }
            f.setAccessible(true);
            Class<?> t = f.getType();
            String at = "loop " + loop + " " + f.getName();
            if (t == double.class) {
                assertEquals(at, Double.doubleToRawLongBits(f.getDouble(x)), Double.doubleToRawLongBits(f.getDouble(y)));
            } else if (t == int.class || t == long.class || t == boolean.class) {
                assertEquals(at, f.get(x), f.get(y));
            } else if (t.isEnum()) {
                assertEquals(at, f.get(x), f.get(y));
            }
        }
    }
}
