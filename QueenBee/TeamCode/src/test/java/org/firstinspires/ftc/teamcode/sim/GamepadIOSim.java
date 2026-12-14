package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;

/** Two scripted gamepads (a scenario sets the sticks and buttons); rumble and LED requests are recorded only. */
public final class GamepadIOSim implements GamepadIO {
    /** The scripted pads; a scenario writes them between loops. */
    public final GamepadInputs script = new GamepadInputs();
    long rumbleRequests;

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
            }
        }
    }
}
