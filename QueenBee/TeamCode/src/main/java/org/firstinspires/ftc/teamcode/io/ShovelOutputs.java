package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * FLOWER shovel command: one position per loop. Only {@code subsystems/Shovel} sets these fields
 * ({@code ShovelOwnerTest}), so its FLOWER-target and empty-robot checks cannot be bypassed.
 * <p>
 * Limp ({@link #pwmEnabled} false) removes the servo signal, so it holds no torque [VERIFY SHOVEL-v2]. It lasts until a
 * loop with {@link #commanded} and {@link #pwmEnabled} both true, so the safe default leaves a limp shovel limp and a held
 * one held.
 */
public final class ShovelOutputs implements LogFields {
    public boolean commanded; // false = nothing is sent
    public double positionCmd; // servo units
    public boolean pwmEnabled = true; // false = limp

    @Override
    public void write(LogRecord r) {
        r.putBool(commanded);
        r.putDouble(positionCmd);
        r.putBool(pwmEnabled);
    }

    @Override
    public void read(LogRecord r) {
        commanded = r.getBool();
        positionCmd = r.getDouble();
        pwmEnabled = r.getBool();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        commanded = false;
        pwmEnabled = true;
    }

    /** Asked limp this loop: no position is sent, whatever {@link #commanded} says. */
    public boolean limp() {
        return !pwmEnabled;
    }

    /**
     * The servo channels this loop's position goes to: 0 while limp, not commanded, or not finite; otherwise the shovel's
     * channel count clamped to 1 to {@link ShovelInputs#MAX_CHANNELS}.
     */
    public int channelsToSend(int channels) {
        if (!pwmEnabled || !commanded || Double.isNaN(positionCmd) || Double.isInfinite(positionCmd)) {
            return 0;
        }
        return Math.max(1, Math.min(ShovelInputs.MAX_CHANNELS, channels));
    }
}
