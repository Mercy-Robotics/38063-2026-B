package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.telemetry.DsScreen;
import org.junit.Test;

/**
 * TEST-PLAN.md 3.6 for the TeleOp program: steps 7 and 10, the rumble, the LED, and the Driver Station screen allocate
 * nothing after warm-up, through the assists, the dock, and the forced park.
 */
public class TeleOpZeroAllocTest {
    @Test
    public void theTeleOpLoopAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue(meter != null);
        TestView v = new TestView().set("Assist.SCORE_SPOT_RANGE_M", 0.99);
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_TELEOP, v);
        DsScreen screen = new DsScreen(v);
        r.pose(0.6, 1.0, 0.0).play().step();
        ForcedPark fp = r.intent().forcedPark();
        final int[] k = {0};
        Runnable work = () -> {
            // each run: 12 s of TeleOp left, so the endgame cue, PARK NOW, and the takeover all happen inside it
            fp.reset();
            fp.start(r.ctx.tS);
            fp.setAutoStart(r.ctx.tS + 12.0 - ForcedPark.TELE_LENGTH_S - ForcedPark.AUTO_TO_TELE_S);
            for (int i = 0; i < 500; i++) {
                int phase = (k[0]++ / 50) % 6;
                r.releaseAll();
                switch (phase) {
                    case 0:
                        r.rt(1.0);
                        break;
                    case 1:
                        r.lt(1.0);
                        break;
                    case 2:
                        r.hold(0, GamepadInputs.DPAD_DOWN);
                        break;
                    case 3:
                        r.sticks(0.9, 0.2, 0.1).hold(0, GamepadInputs.RIGHT_BUMPER);
                        break;
                    case 4:
                        r.hold(1, k[0] % 10 == 0 ? GamepadInputs.RIGHT_BUMPER : 0).hold(0, GamepadInputs.Y);
                        break;
                    default:
                        r.sticks(0.3, 0, 0);
                        break;
                }
                r.step();
                screen.update(r.prog, r.in, r.s, r.ctx);
            }
        };
        for (int i = 0; i < 4; i++) {
            work.run();
        }
        assertEquals(0L, meter.steadyState(work, 10, new long[10]));
    }
}
