package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/** The gate and the lane against a second, independent reading of the robot's CAD. */
public final class GateBenchTest {
    private static final double P = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    private static final double N = 0.5 * FieldConfig.PIECE_NECTAR_DIAMETER_M;
    private static final double SLOW = 0.350;
    private static final double FAST = 0.258;

    @Test
    public void theFingerLeavesFullRoomForAsLongAsTheCadSays() {
        assertEquals(0.146, GateBench.fullRoomS(P, SLOW), 0.004);
        assertEquals(0.064, GateBench.fullRoomS(N, SLOW), 0.004);
        assertEquals(0.108, GateBench.fullRoomS(P, FAST), 0.004);
        assertEquals(0.047, GateBench.fullRoomS(N, FAST), 0.004);
    }

    /** One gate turn with the balls' own speed asked, any touch holding the finger. */
    private static GateBench.Result turn(String balls, double mps, double turnS) {
        return GateBench.run(GateBench.profile("" + mps), 30.0, GateBench.profile("0:0, " + turnS + ":360"), balls, turnS, 0.0, 1.0);
    }

    private static boolean held(GateBench.Result r) {
        return r.lagDeg > 1.0;
    }

    @Test
    public void noTurnLetsExactlyOneOfTwoTouchingBallsOut() {
        for (double turnS : new double[] {SLOW, FAST}) {
            for (String q : new String[] {"PP", "PN", "NP", "NN"}) {
                for (double v : new double[] {0.5, 1.0, 1.5, 2.0, 2.6, 3.0}) {
                    GateBench.Result r = turn(q, v, turnS);
                    String what = q + " at " + v + " m/s, turn " + turnS;
                    assertTrue(what, r.pastFingerS.size() == 2 || held(r));
                    if (v == 0.5) {
                        assertTrue(what + " holds the finger", held(r));
                    }
                    if (v == 3.0 && !(q.equals("NN") && turnS == FAST)) { // the two readings differ on that one
                        assertEquals(what, 2, r.pastFingerS.size());
                    }
                }
            }
        }
    }

    /**
     * At 10 m/s^2 a ball gains speed so slowly that the finger often catches the second one. The other reading holds more of
     * them (POLLEN, NECTAR at every speed): it steps the finger by 2 degrees and the balls by 2 mm and stops a ball dead at
     * every touch, and the same rules on fine steps give these.
     */
    @Test
    public void slowBallsAreCaughtByTheFinger() {
        String[][] all = {{"PP", "h22222", "h22222"}, {"PN", "h22222", "hhhhhh"}, {"NP", "h22222", "hhhhhh"}, {"NN", "hhhhhh", "hhhhhh"}};
        double[] v = {0.5, 1.0, 1.5, 2.0, 2.6, 3.0};
        for (String[] q : all) {
            for (int t = 0; t < 2; t++) {
                StringBuilder got = new StringBuilder();
                for (double mps : v) {
                    double turnS = t == 0 ? SLOW : FAST;
                    GateBench.Result r = GateBench.run(GateBench.profile("" + mps), 10.0,
                            GateBench.profile("0:0, " + turnS + ":360"), q[0], turnS, 0.0, 1.0);
                    got.append(held(r) ? "h" : "" + r.pastFingerS.size());
                }
                assertEquals(q[0] + (t == 0 ? " slow" : " fast"), q[t + 1], got.toString());
            }
        }
    }

    @Test
    public void oneBallAloneIsClean() {
        for (String q : new String[] {"P", "N"}) {
            for (double v : new double[] {1.0, 2.0, 3.0}) {
                for (double turnS : new double[] {SLOW, FAST}) {
                    GateBench.Result r = turn(q, v, turnS);
                    assertEquals(1, r.pastFingerS.size());
                    assertTrue(!held(r));
                }
            }
        }
    }

    @Test
    public void fourPollenGetOutInOneOpeningAtTwoMetersPerSecond() {
        assertEquals(4, turn("PPPP", 2.0, SLOW).pastFingerS.size());
    }

    /** The finger stays open and the lane's wheels follow {@code lane}. */
    private static int out(String balls, String lane) {
        return GateBench.run(GateBench.profile(lane), Double.NaN, GateBench.profile("180"), balls, SLOW, 0.0, 2.5).pastFingerS.size();
    }

    @Test
    public void noWheelTouchesTheThirdPollenSoOnlyAFourthBallPushesIt() {
        double s = GateBench.run(GateBench.profile("0"), Double.NaN, GateBench.profile("0"), "PPP", SLOW, 0.0, 0.001).leftAtS.get(2);
        assertEquals(-0.0426, IndexerPath.xAt(s), 0.001);
        assertEquals(0.0517, P + 0.012 + IndexerPath.upAt(s), 0.001);
        assertEquals(0, IndexerPath.drivenSides(s, P));
        assertEquals("it stays behind", 2, out("PPP", "4"));
        assertEquals("a fourth ball pushes it", 4, out("PPPP", "4"));
        assertEquals("wheels always touch a NECTAR", 3, out("PPN", "4"));
    }

    @Test
    public void reversingTheWholeQueueBeforeTheGateOpensBringsAllThree() {
        for (String q : new String[] {"PPP", "NPP", "PNP"}) {
            for (String fwd : new String[] {"2", "4"}) {
                int n = GateBench.run(GateBench.profile("0:-1, 0.3:-1, 0.35:" + fwd), Double.NaN,
                        GateBench.profile("0:0, 0.3:0, 0.46:180"), q, SLOW, 0.0, 2.5).pastFingerS.size();
                assertEquals(q + " at " + fwd + " m/s", 3, n);
            }
        }
    }

    @Test
    public void backingOffToTheSecondWheelAndRunningAgainBringsTheThirdPollen() {
        assertEquals(3, out("PPP", "0:4, 0.3:4, 0.35:-1, 0.75:-1, 0.8:4"));
    }
}
