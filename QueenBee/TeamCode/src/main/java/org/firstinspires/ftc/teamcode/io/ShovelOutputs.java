package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * FLOWER shovel v2 command (M1-PLAN.md 3.3; M5-PLAN.md 3.3 and G19): one position per loop, sent on change.
 * {@code commanded} false (the safe default) sends nothing, so nothing moves. Only the shovel owner sets these fields
 * ({@code ShovelOwnerTest}): from M5 only {@code subsystems/Shovel}, driven by {@code ShovelMachine}, whose FLOWER-target
 * and empty-robot checks then cannot be bypassed. FLOWER only, never a floor scoop.
 * <p>
 * <b>Limp</b> ({@link #pwmEnabled} false; SHOVEL-SPEC-v2 8.1 and F6, R203, provisional [VERIFY SHOVEL-v2]): the servo
 * gets no signal, so it holds no torque: after the seat at INSERT (shoes on the tile) and at the STOW contact (lugs on
 * the pads). No position is sent while limp, and the hardware turns the PWM off once, through the slow-write queue. The
 * limp state stays until the next loop with {@link #pwmEnabled} true <i>and</i> {@link #commanded} true: that position
 * write turns the signal on again. So the safe default ({@code commanded} false, {@code pwmEnabled} true) changes
 * nothing: a limp shovel stays limp, a held one keeps its last pulse.
 */
public final class ShovelOutputs {
    /** Send {@link #positionCmd} this loop (false = nothing sent). */
    public boolean commanded;
    /** Shovel position (servo units); the hardware maps it to a second corner-pivot servo if the spec has one [WAIT SHOVEL-SPEC-v2]. */
    public double positionCmd;
    /** False = limp: no signal, no position sent (see the class comment). True (the default) = normal. */
    public boolean pwmEnabled = true;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(commanded);
        r.putDouble(positionCmd);
        r.putBool(pwmEnabled);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        commanded = r.getBool();
        positionCmd = r.getDouble();
        pwmEnabled = r.getBool();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything, the PWM state unchanged. */
    public void safe() {
        commanded = false;
        pwmEnabled = true;
    }

    /** Asked limp this loop: no position is sent, whatever {@link #commanded} says. */
    public boolean limp() {
        return !pwmEnabled;
    }

    /**
     * The servo channels this loop's position goes to: 0 while limp, else {@link ShovelIO#channelsToSend}. Every world
     * uses this, so a limp shovel never gets a position (which would turn its signal back on).
     */
    public int channelsToSend(int channels) {
        return pwmEnabled ? ShovelIO.channelsToSend(this, channels) : 0;
    }
}
