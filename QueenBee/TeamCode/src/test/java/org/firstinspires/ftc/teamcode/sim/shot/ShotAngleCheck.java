package org.firstinspires.ftc.teamcode.sim.shot;

import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * A tool, not a test: balls through the contact simulator from angled spots, with the approach limit of the robot's
 * solver opened to {@code args[0]} deg. Bearing is off the CELL's outward axis; both signs are shot.
 */
public final class ShotAngleCheck {
    public static void main(String[] args) {
        double limit = Double.parseDouble(args[0]);
        double speed = args.length > 1 ? Double.parseDouble(args[1]) : 0.0;
        double[] bearings = {0, 30, 45, 55, 60, 65, 70, 75};
        double[] ranges = {0.75, 1.0, 1.4, 1.9};
        long[] seeds = {6101, 7, 99, 2027};
        System.out.println("approachLimit " + limit + " deg, across speed " + speed + " m/s");
        System.out.println("bearing,range,shots,fired,made,madeOfFired,meanP,outcomes");
        int[][] bin = new int[2][10];
        for (double b : bearings) {
            int[] tot = new int[3];
            for (double r : ranges) {
                int shots = 0, fired = 0, made = 0;
                double pSum = 0;
                Map<String, Integer> out = new TreeMap<>();
                for (long seed : seeds) {
                    ShotTruthWorld w = new ShotTruthWorld(ShotTruthWorld.Kind.DRAWN, seed,
                            ShotTruthWorld.RobotValues.fromRobot());
                    ShotRig rig = new ShotRig(w);
                    SolverPolicy solver = new SolverPolicy(rig);
                    solver.step().params().approachLimitRad = Math.toRadians(limit);
                    if (args.length > 2) {
                        solver.step().params().sotmApproachLimitRad = Math.toRadians(Double.parseDouble(args[2]));
                    }
                    ShotRig.Spot spot = new ShotRig.Spot();
                    ShotRig.ShotRecord rec = new ShotRig.ShotRecord();
                    for (int i = 0; i < 20; i++) {
                        int side = i % 2 == 0 ? 1 : -1;
                        spot.set(r, Math.toRadians(b * side), Math.toRadians(new double[]{-60, -20, 20, 60}[i / 2 % 4]),
                                i % 4 < 2 ? ShotTruthWorld.POLLEN : ShotTruthWorld.NECTAR);
                        if (speed > 0) {
                            double a = rig.outwardAngleRad() + spot.bearingRad;
                            double v = i / 4 % 2 == 0 ? speed : -speed;
                            spot.moving(-Math.sin(a) * v, Math.cos(a) * v, 0);
                        }
                        rig.shoot(solver, spot, rec);
                        shots++;
                        if (rec.fired) {
                            fired++;
                            pSum += rec.pMake;
                            if (rec.made) made++;
                            // by the true angle off the CELL's axis at the release, 10 deg bins
                            double dx = rig.xM - rig.aimX(), dy = rig.yM - rig.aimY();
                            double off = Math.abs(Math.IEEEremainder(Math.atan2(dy, dx) - rig.outwardAngleRad(), 2 * Math.PI));
                            int k = Math.min(9, (int) (Math.toDegrees(off) / 10 + 0.5));
                            bin[0][k]++;
                            if (rec.made) bin[1][k]++;
                            out.merge(String.valueOf(rec.outcome), 1, Integer::sum);
                        } else {
                            out.merge("REFUSED_" + rec.reasonName, 1, Integer::sum);
                        }
                    }
                }
                tot[0] += shots;
                tot[1] += fired;
                tot[2] += made;
                System.out.printf(Locale.ROOT, "%.0f,%.2f,%d,%d,%d,%.3f,%.3f,%s%n", b, r, shots, fired, made,
                        fired == 0 ? 0 : made / (double) fired, fired == 0 ? 0 : pSum / fired, out);
            }
            System.out.printf(Locale.ROOT, "TOTAL %.0f deg: shots %d fired %d made %d (%.3f of fired)%n", b, tot[0], tot[1],
                    tot[2], tot[1] == 0 ? 0 : tot[2] / (double) tot[1]);
        }
        for (int k = 0; k < 10; k++) {
            if (bin[0][k] > 0) System.out.printf(Locale.ROOT, "true angle %d deg (+-5): fired %d made %d (%.3f)%n", 10 * k,
                    bin[0][k], bin[1][k], bin[1][k] / (double) bin[0][k]);
        }
    }
}
