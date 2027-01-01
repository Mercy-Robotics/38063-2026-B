package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.junit.After;
import org.junit.Test;

/** The camera finds how far a FLOWER stands from its drawn place. */
public class FlowerAlignTest {
    @After
    public void perfectField() {
        SimTruth.draw(0);
    }

    /** The red wall FLOWER {@code offM} along its wall, seen from the pre-dock place {@code sideM} off its drawn axis. */
    private static WorldView look(double offM, double sideM, int pollen, boolean yellow) {
        SimTruth.flowerY[0] += offM;
        GeometricWebcam.Options o = new GeometricWebcam.Options();
        o.yellowPipes = yellow;
        WorldBench b = new WorldBench(Alliance.RED, 7, 25.0, o, PartnerPreset.P7_NO_SHOW);
        b.sim.balls().drain().pollen[0] = pollen;
        b.start(MatchInputs.Kind.TELEOP);
        b.place(StaticMap.flowerX(0) + 0.56, StaticMap.flowerY(0) + sideM, Math.PI);
        b.run(0.6);
        return b.model.view();
    }

    @Test
    public void measuresAMisplacedFlowerFullOrEmpty() {
        for (double off : new double[] {-0.04, -0.02, 0.0, 0.02, 0.04}) {
            for (int pollen : new int[] {0, 4}) {
                for (boolean yellow : new boolean[] {false, true}) {
                    SimTruth.draw(0);
                    WorldView v = look(off, 0.03, pollen, yellow);
                    assertEquals("off " + off + " pollen " + pollen + " yellow " + yellow, off, v.flowerShiftYM(0), 0.006);
                    assertEquals(0.0, v.flowerShiftXM(0), 0.0);
                    assertEquals("only the one seen", 0.0, v.flowerShiftXM(1), 0.0);
                }
            }
        }
    }

    @Test
    public void aFlowerTooFarOutOfPlaceIsNotBelieved() {
        assertEquals(0.0, look(0.15, 0.0, 4, false).flowerShiftYM(0), 0.0);
    }

    @Test
    public void onePipeAloneMovesNothing() {
        FlowerAlign a = new FlowerAlign(CameraModel.fromConfigAtPitch(Math.toRadians(25.0)));
        WebcamInputs w = new WebcamInputs();
        w.flowerKey = 0;
        w.flowerColumnPx = 4000;
        w.flowerLeftU = 190.0;
        w.flowerRightU = 215.0;
        WorldTable out = new WorldTable();
        for (int i = 0; i < 10; i++) {
            a.read(w, StaticMap.flowerX(0) + 0.56, StaticMap.flowerY(0), -1.0, 0.0, 0.0);
        }
        a.publish(out);
        assertEquals(0.0, out.flowerShiftYM(0), 0.0);
    }

    /** Against the CAD mesh: the bed hides the least of the FLOWER when down, and the most halfway round. */
    @Test
    public void theShovelHidesOnlyTheFootOfTheFlower() {
        assertEquals(0.090, GeometricWebcam.shovelHidesM(120.0, 0.35), 0.004);
        assertEquals(0.140, GeometricWebcam.shovelHidesM(120.0, 0.28), 0.004);
        assertTrue(GeometricWebcam.shovelHidesM(0.0, 0.35) < 0.0);
    }
}
