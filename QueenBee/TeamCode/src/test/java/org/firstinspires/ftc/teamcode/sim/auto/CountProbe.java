package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/** Lab only: the counted balls against the balls really aboard, over the whole match. */
final class CountProbe {
    /** Standing this long with no shot and no change of balls aboard is a stall. */
    static final double STALL_S = 3.0;
    private double lastT = Double.NaN;
    private double quietSinceS = Double.NaN;
    private boolean stalled;
    private int stalls, mostAboard, overMax, emptyTurns, poseJumps, aboard = -1, launches = -1;
    private double overS, stallS, x = Double.NaN, y;
    private SuperState.Fire fire;
    private int was = -1;

    void tick(SimWorld world, RobotState q) {
        double t = world.nowNs() * 1e-9;
        double dt = Double.isNaN(lastT) ? 0.0 : Math.min(0.1, t - lastT);
        lastT = t;
        int real = world.balls().controlled();
        int shot = world.balls().launcher().launches;
        int held = q.sup.heldCount;
        boolean still = Math.hypot(world.chassis.vxMps, world.chassis.vyMps) < 0.02;
        mostAboard = Math.max(mostAboard, real);
        if (Boolean.getBoolean("cp") && (real != aboard || held != was || q.sup.fire != fire)) {
            System.out.printf("CP %.2f real %d held %d known %s idx %s goal %s fire %s%n", t, real, held, q.sup.countKnown, q.sup.index, q.sup.goal, q.sup.fire);
        }
        was = held;
        if (q.sup.countKnown && held > real) {
            overMax = Math.max(overMax, held - real);
            overS += dt;
        }
        if (q.sup.fire == SuperState.Fire.FEED_ONE && fire != SuperState.Fire.FEED_ONE && real == 0) {
            emptyTurns++;
        }
        fire = q.sup.fire;
        if (still && !Double.isNaN(x) && Math.hypot(q.xM - x, q.yM - y) > 0.05) {
            poseJumps++;
        }
        x = q.xM;
        y = q.yM;
        if (!still || real != aboard || shot != launches) {
            quietSinceS = t;
            stalled = false;
        } else if (t - quietSinceS >= STALL_S) {
            stalls += stalled ? 0 : 1;
            stallS += stalled ? dt : STALL_S;
            stalled = true;
        }
        aboard = real;
        launches = shot;
    }

    void print(long seed, int g407) {
        System.out.printf("COUNT seed %d: stalls %d (%.1f s), most aboard %d, counted-real max %d, over %.1f s, empty gate turns %d, pose jumps at rest %d, G407 %d%n",
                seed, stalls, stallS, mostAboard, overMax, overS, emptyTurns, poseJumps, g407);
    }
}
