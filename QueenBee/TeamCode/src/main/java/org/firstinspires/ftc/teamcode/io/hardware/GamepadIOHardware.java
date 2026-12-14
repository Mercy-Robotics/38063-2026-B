package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;

/**
 * The two Driver Station gamepads (PORT-MAP.md 15): sticks, triggers (analog), and the button bits of
 * {@link GamepadInputs}, copied once at step 3 so every later step sees one consistent snapshot. Rumble is sent when
 * {@code rumbleMs > 0}; the LED color when it changes. No hub transaction. Never throws.
 */
@PortedFrom("skeleton:hardware/Pads.java")
public final class GamepadIOHardware implements GamepadIO {
    private final Dev.Pad[] pads;
    private final int[] sentRgb = {-1, -1};
    private final Faults faults;
    private final int id;

    GamepadIOHardware(Dev.Pad pad1, Dev.Pad pad2, Faults faults) {
        pads = new Dev.Pad[] {pad1, pad2};
        this.faults = faults;
        this.id = faults.register("Gamepads");
    }

    @Override
    public void updateInputs(GamepadInputs in) {
        for (int i = 0; i < GamepadInputs.PADS; i++) {
            Dev.Pad p = pads[i];
            if (p == null) {
                clear(in, i);
                continue;
            }
            try {
                in.connected[i] = p.connected();
                in.leftX[i] = p.leftX();
                in.leftY[i] = p.leftY();
                in.rightX[i] = p.rightX();
                in.rightY[i] = p.rightY();
                in.leftTrigger[i] = p.leftTrigger();
                in.rightTrigger[i] = p.rightTrigger();
                in.buttons[i] = p.buttons();
            } catch (Throwable t) {
                clear(in, i);
                faults.fault(id);
            }
        }
    }

    private static void clear(GamepadInputs in, int i) {
        in.connected[i] = false;
        in.leftX[i] = 0;
        in.leftY[i] = 0;
        in.rightX[i] = 0;
        in.rightY[i] = 0;
        in.leftTrigger[i] = 0;
        in.rightTrigger[i] = 0;
        in.buttons[i] = 0;
    }

    @Override
    public void applyOutputs(GamepadOutputs out) {
        for (int i = 0; i < GamepadInputs.PADS; i++) {
            Dev.Pad p = pads[i];
            if (p == null) {
                continue;
            }
            try {
                if (out.rumbleMs[i] > 0) {
                    p.rumble(out.rumbleMs[i]);
                }
                int rgb = out.ledRgb[i] & 0xFFFFFF;
                if (rgb != sentRgb[i]) {
                    p.led(((rgb >> 16) & 0xFF) / 255.0, ((rgb >> 8) & 0xFF) / 255.0, (rgb & 0xFF) / 255.0);
                    sentRgb[i] = rgb;
                }
            } catch (Throwable t) {
                faults.fault(id); // tried again next loop
            }
        }
    }
}
