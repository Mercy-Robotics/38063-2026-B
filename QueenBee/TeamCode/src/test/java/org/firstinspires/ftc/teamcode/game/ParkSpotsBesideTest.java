package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/** The side ParkSpots.beside takes around an opponent near the LOADING ZONE's middle. */
public class ParkSpotsBesideTest {
    private static final double MID =
            0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);

    /** +1 when the pose is above the opponent, -1 below. */
    private static int side(double opponentOff, double ourOff) {
        double[] out = new double[3];
        ParkSpots.beside(Alliance.RED, 0.3, MID + opponentOff, MID + ourOff, 0.0, out);
        return out[1] > MID + opponentOff ? 1 : -1;
    }

    @Test
    public void within29MillimetersWeStayOnOurSide() {
        for (double off : new double[] {-0.029, 0.029}) {
            assertEquals("we are below, opponent at " + off, -1, side(off, -0.5));
            assertEquals("we are above, opponent at " + off, 1, side(off, 0.5));
        }
    }

    @Test
    public void from31MillimetersWeTakeTheRoomierSide() {
        for (double ours : new double[] {-0.5, 0.5}) {
            assertEquals("opponent above the middle", -1, side(0.031, ours));
            assertEquals("opponent below the middle", 1, side(-0.031, ours));
        }
    }
}
