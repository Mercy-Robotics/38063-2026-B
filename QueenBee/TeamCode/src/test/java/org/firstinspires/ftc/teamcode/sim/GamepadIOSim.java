package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;

/**
 * Two scripted gamepads (a scenario or the M5 {@code SimDriver} sets the sticks and buttons); rumble and LED requests
 * are recorded only: per pad, the rumble requests, the last rumble length and its sim time, and the last LED color and
 * how many times it changed (M5: the driver tests check the cues).
 */
public final class GamepadIOSim implements GamepadIO {
    /** The scripted pads; a scenario writes them between loops. */
    public final GamepadInputs script = new GamepadInputs();
    long rumbleRequests;
    /** Per pad: rumble requests, the last request's length (ms) and sim time (ns), the LED color and its changes. */
    public final long[] rumbles = new long[GamepadInputs.PADS];
    public final int[] lastRumbleMs = new int[GamepadInputs.PADS];
    public final long[] lastRumbleNs = new long[GamepadInputs.PADS];
    public final int[] ledRgb = new int[GamepadInputs.PADS];
    public final long[] ledChanges = new long[GamepadInputs.PADS];
    /** The sim clock for the records (set by {@code SimParts}; null: times are 0). */
    SimWorld world;

    GamepadIOSim() {
        script.connected[0] = true;
        script.connected[1] = true;
    }

    @Override
    public void updateInputs(GamepadInputs in) {
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            in.leftX[p] = script.leftX[p];
            in.leftY[p] = script.leftY[p];
            in.rightX[p] = script.rightX[p];
            in.rightY[p] = script.rightY[p];
            in.leftTrigger[p] = script.leftTrigger[p];
            in.rightTrigger[p] = script.rightTrigger[p];
            in.buttons[p] = script.buttons[p];
            in.connected[p] = script.connected[p];
        }
    }

    @Override
    public void applyOutputs(GamepadOutputs out) {
        for (int p = 0; p < GamepadInputs.PADS; p++) {
            if (out.rumbleMs[p] > 0) {
                rumbleRequests++;
                rumbles[p]++;
                lastRumbleMs[p] = out.rumbleMs[p];
                lastRumbleNs[p] = world == null ? 0L : world.nowNs();
            }
            if (out.ledRgb[p] != ledRgb[p]) {
                ledRgb[p] = out.ledRgb[p];
                ledChanges[p]++;
            }
        }
    }
}
