package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.sim.SimTruth;

/**
 * Scratch: one full match on a field with one known setup error the robot is not told about. Args: case, error (m or deg),
 * AUTO choice, seed. {@code offsets.sh} holds the set.
 */
public final class OffsetSet {
    private OffsetSet() {
    }

    public static void main(String[] a) {
        SimTruth.draw(0);
        apply(a[0], Double.parseDouble(a[1]));
        System.out.println("OFFSET " + a[0] + " " + a[1]);
        FullMatch.main(new String[] {a[2], a[3]});
    }

    static void apply(String what, double e) {
        switch (what) {
            case "flowerSide": // along each wall, toward higher x or y
                for (int f = 0; f < 4; f++) {
                    (f % 2 == 0 ? SimTruth.flowerY : SimTruth.flowerX)[f] += e;
                }
                break;
            case "flowerOut": // off each wall, into the field
                for (int f = 0; f < 4; f++) {
                    (f % 2 == 0 ? SimTruth.flowerX : SimTruth.flowerY)[f] += f == 0 || f == 3 ? e : -e;
                }
                break;
            case "hiveX":
                SimTruth.frameX += e;
                break;
            case "hiveY":
                SimTruth.frameY += e;
                break;
            case "hiveTurn":
                SimTruth.frameCos = StrictMath.cos(StrictMath.toRadians(e));
                SimTruth.frameSin = StrictMath.sin(StrictMath.toRadians(e));
                break;
            case "walls": // every wall into the field, its FLOWER with it
                for (int i = 0; i < 4; i++) {
                    SimTruth.wall[i] += i % 2 == 0 ? e : -e;
                }
                apply("flowerOut", e);
                break;
            default:
                throw new IllegalArgumentException(what);
        }
    }
}
