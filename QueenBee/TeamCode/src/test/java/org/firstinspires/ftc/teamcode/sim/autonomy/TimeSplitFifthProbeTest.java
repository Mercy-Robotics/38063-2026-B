package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

/** Temporary probe, not for main: where the time goes in the matches 5136 and 5140 with S1's window at 65 mm. */
public class TimeSplitFifthProbeTest {
    @Test
    public void probe() {
        SimCalibration.apply();
        for (long seed : new long[] {5136L, 5140L}) {
            AutonomySim.Run a = AutonomySim.autonomous(seed, AutonomySim.Arena.NONE, KineticPort.NONE,
                    new StepMeter(null, 40_000), true, AutonomySim.Stack.RULES_WEBCAM);
            a.run.balls.path().s1HalfWindowM = 0.0325;
            final double[] s = new double[SuperState.Index.values().length + 3]; // per state, intake on, held, unknown
            final double[] last = {Double.NaN, Double.NaN}; // loop time, shot time
            final int[] n = {0, 0}; // launched, captured
            final StringBuilder shots = new StringBuilder();
            final StringBuilder counts = new StringBuilder();
            final String[] was = {""};
            a.run.perLoop(() -> {
                double t = a.run.sinceStartS();
                double dt = Double.isNaN(last[0]) ? 0.0 : t - last[0];
                last[0] = t;
                SuperState sup = a.run.sup();
                s[sup.index.ordinal()] += dt;
                int m = SuperState.Index.values().length;
                s[m] += a.run.world.intakePower() > 0.0 ? dt : 0.0;
                s[m + 1] += (sup.ledFlags & 1 << 10) != 0 ? dt : 0.0;
                s[m + 2] += sup.countKnown ? 0.0 : dt;
                String now = sup.heldCount + (sup.countKnown ? "" : "?") + "/" + a.run.balls.controlled();
                if (!now.equals(was[0])) {
                    was[0] = now;
                    counts.append(String.format(" %.1f=%s", t, now));
                }
                int launched = a.run.balls.path().launched;
                if (launched > n[0]) {
                    shots.append(String.format(Double.isNaN(last[1]) || t - last[1] > 1.5 ? " | %.1f" : " %.1f", t));
                    last[1] = t;
                    n[0] = launched;
                }
                n[1] = a.run.balls.capture().captured;
            });
            a.run.init(Scenarios.TELEOP_INIT_S);
            a.run.start();
            a.run.playToEnd();
            AutonomySim.restore();
            StringBuilder states = new StringBuilder();
            int m = SuperState.Index.values().length;
            for (SuperState.Index i : SuperState.Index.values()) {
                states.append(String.format(" %s %.1f", i, s[i.ordinal()]));
            }
            System.out.printf("SPLIT %d pts %d shot %d captured %d intakeOnS %.1f heldS %.1f unknownS %.1f |%s%n", seed,
                    a.points(), n[0], n[1], s[m], s[m + 1], s[m + 2], states);
            System.out.println("SPLIT " + seed + " shot times " + shots);
            System.out.println("SPLIT " + seed + " count/aboard" + counts);
        }
        SimCalibration.restore();
    }
}
