package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/**
 * Every wait has a timeout (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 10): on a frozen world (no encoder moves, no
 * sensor edges, the wheel never at speed, the shovel feedback still) under every goal and the fire ask, no machine
 * stays in a waiting state longer than its bound. A rest state (EMPTY, HOLDING, CLOSED, IDLE, STOWED, DOWN, STOW, GATE,
 * the faults, JAM_CLEAR after JAM_FAULT) may last forever; a waiting state must end.
 */
public class WaitsHaveTimeoutsTest {
    /** Longer than every machine timeout at its start value (the longest is the shovel FLOWER timeout). */
    private static final double BOUND_S = 20.0;
    private static final int LOOPS = (int) (60.0 / SuperRig.DT);

    private static boolean waiting(Enum<?> e) {
        switch (e.name()) {
            case "EMPTY":
            case "HOLDING":
            case "COLLECTING":
            case "CLOSED":
            case "UNKNOWN_PHASE":
            case "FAULT":
            case "IDLE":
            case "DONE":
            case "ABORT":
            case "STOWED":
            case "TRACKING":
            case "READY":
            case "BLOCKED":
            case "ZERO_UNKNOWN":
            case "DOWN":
            case "UP":
            case "STOW":
            case "GATE":
            case "UNCONFIRMED":
            case "VALID":
            case "INVALID":
                return false;
            default:
                return true;
        }
    }

    private static final class Watch {
        Enum<?> last;
        double since;
        double worst;
        String worstName = "";

        void see(Enum<?> now, double t) {
            see(now, t, false);
        }

        void see(Enum<?> now, double t, boolean rest) {
            if (now != last || rest) {
                last = now;
                since = t;
            } else if (waiting(now) && t - since > worst) {
                worst = t - since;
                worstName = now.getDeclaringClass().getSimpleName() + "." + now.name();
            }
        }
    }

    private static void run(Goal g, boolean fire, boolean pull, long seed) {
        SuperRig rig = new SuperRig();
        rig.startTeleOp();
        Watch[] w = new Watch[7];
        for (int i = 0; i < w.length; i++) {
            w[i] = new Watch();
        }
        Random rnd = new Random(seed);
        double t = 0.0;
        for (int k = 0; k < LOOPS; k++) {
            rig.req.clear();
            rig.req.ask(g, Requests.Source.DRIVER);
            rig.req.fireAsked = fire;
            rig.req.liftUpHold = g == Goal.PARK;
            if (pull) {
                rig.req.ask(Goal.FLOWER, Requests.Source.DRIVER);
            }
            // a stuck S2 or a flickering one: either way nothing moves
            rig.in.indexer.s2Blocked = seed % 2 == 0 ? rnd.nextInt(50) == 0 : true;
            rig.loop();
            t += SuperRig.DT;
            SuperState s = rig.s();
            // JAM_CLEAR after JAM_FAULT is the fault's rest (power 0 until the next INIT), not a wait
            boolean jamFault = s.jam(SuperState.JamMotor.INTAKE).state == SuperState.JamState.FAULT
                    || s.jam(SuperState.JamMotor.INDEXER).state == SuperState.JamState.FAULT;
            w[0].see(s.index, t, jamFault && s.index == SuperState.Index.JAM_CLEAR);
            w[1].see(s.gate, t);
            w[2].see(s.fire, t);
            w[3].see(s.lift, t);
            w[4].see(s.shovel, t);
            w[5].see(s.rehome, t);
            w[6].see(s.zero, t);
        }
        for (Watch x : w) {
            assertTrue(g + " fire=" + fire + ": " + x.worstName + " waited " + x.worst + " s", x.worst <= BOUND_S);
        }
    }

    @Test
    public void everyGoalOnAFrozenWorld() {
        long seed = 1;
        for (Goal g : Goal.values()) {
            run(g, false, false, seed++);
            run(g, true, false, seed++);
        }
    }

    @Test
    public void aFlowerPullOnAFrozenWorld() {
        run(Goal.FLOWER, false, true, 7);
        run(Goal.SCORE, true, true, 8);
    }
}
