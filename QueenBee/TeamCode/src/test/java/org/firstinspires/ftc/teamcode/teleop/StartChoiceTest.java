package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

/** PORT-MAP.md 6.3 RT in INIT; M5-PLAN.md G25: NONE and START PLACE (AUTO waits for the M6 hand-off). */
public class StartChoiceTest {
    private static final double EPS = 1e-9;

    @Test
    public void rtStepsNoneAndStartPlaceWithoutAuto() {
        StartChoice c = new StartChoice();
        assertEquals(StartChoice.Option.NONE, c.option());
        assertFalse(c.seeds());
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        assertTrue(c.seeds());
        assertEquals("START PLACE", c.label());
        c.next();
        assertEquals(StartChoice.Option.NONE, c.option());
    }

    @Test
    public void aHandOffMakesAutoTheDefaultUntilTheDriverChooses() {
        StartChoice c = new StartChoice();
        c.setAutoAvailable(true);
        assertEquals(StartChoice.Option.AUTO, c.option());
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        c.setAutoAvailable(false);
        assertEquals("a driver's choice stays", StartChoice.Option.START_PLACE, c.option());
    }

    @Test
    public void startPlaceIsBackOnTheRailCenteredOnTheZoneAndMirroredForBlue() {
        double[] red = new double[3];
        double[] blue = new double[3];
        StartChoice.startPlace(Alliance.RED, red);
        StartChoice.startPlace(Alliance.BLUE, blue);
        assertEquals(FieldConfig.FIELD_RAIL_INSET_M + QbConfig.Size.EXTENT_REAR_M, red[0], EPS);
        assertEquals(0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M), red[1], EPS);
        assertEquals(0.0, red[2], EPS);
        assertEquals(FieldFrames.SIZE_M - red[0], blue[0], EPS);
        assertEquals(FieldFrames.SIZE_M - red[1], blue[1], EPS);
        assertEquals(Math.PI, Math.abs(FieldFrames.wrapRad(blue[2])), EPS);
    }

    @Test
    public void theRigStepsTheChoiceOnRtInInit() {
        TeleOpRig r = new TeleOpRig();
        r.rt(1.0).step();
        r.rt(0.0).step();
        assertEquals(StartChoice.Option.START_PLACE, r.intent().startChoice().option());
        r.hold(0, GamepadInputs.DPAD_RIGHT).step();
        assertEquals(Alliance.BLUE, r.intent().alliance());
    }
}
